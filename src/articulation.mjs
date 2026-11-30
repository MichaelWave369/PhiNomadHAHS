function defaultDesign(){
 return {coreRadius:.48,outerRadius:.95,margin:.01,segments:Array.from({length:6},()=>({min:.60,max:.82,footprint:.075,rate:.06,resistance:20}))};
}

function validate(d){
 const f=Number.isFinite;
 if(!d||!f(d.coreRadius)||d.coreRadius<=0||!f(d.outerRadius)||d.outerRadius<=d.coreRadius||d.outerRadius>1e4||!f(d.margin)||d.margin<0||!Array.isArray(d.segments)||d.segments.length!==6)throw new RangeError("invalid design");
 for(const s of d.segments)if(!s||![s.min,s.max,s.footprint,s.rate,s.resistance].every(f)||s.min<=0||s.max<s.min||s.max>d.outerRadius||s.footprint<=0||s.footprint>d.outerRadius||s.rate<=0||s.resistance<0)throw new RangeError("invalid segment");
}

function positions(d,a){
 validate(d);
 if(!Array.isArray(a)||a.length!==6||a.some((r,i)=>!Number.isFinite(r)||r<d.segments[i].min||r>d.segments[i].max))throw new RangeError("invalid radial positions");
 return a.map((r,i)=>[r*Math.cos(i*Math.PI/3),r*Math.sin(i*Math.PI/3)]);
}

function sweep(d,start,end){
 const a=positions(d,start),b=positions(d,end),gaps=[],tol=1e-10*d.outerRadius;
 for(let i=0;i<6;i++){
 const r=d.segments[i].footprint;
 gaps.push({kind:"inner",i,gap:Math.min(start[i],end[i])-r-d.coreRadius-d.margin});
 gaps.push({kind:"outer",i,gap:d.outerRadius-Math.max(start[i],end[i])-r-d.margin});
 for(let j=0;j<i;j++){
 const x=a[i][0]-a[j][0],y=a[i][1]-a[j][1],dx=b[i][0]-b[j][0]-x,dy=b[i][1]-b[j][1]-y,dd=dx*dx+dy*dy;
 const t=dd===0?0:Math.max(0,Math.min(1,-(x*dx+y*dy)/dd));
 gaps.push({kind:"pair",i,j,fraction:t,gap:Math.hypot(x+t*dx,y+t*dy)-r-d.segments[j].footprint-d.margin});
 }
 }
 const worst=gaps.reduce((a,b)=>a.gap<=b.gap?a:b);
 return {clear:worst.gap>tol,minGap:worst.gap,worst,gaps,tolerance:tol};
}

function initial(d,radial){
 const c=sweep(d,radial,radial);
 if(!c.clear)throw new RangeError("initial geometry not clear");
 return {radial:[...radial],misses:Array(6).fill(0),latched:null,work:0,elapsed:0,steps:0,minGap:c.minGap};
}

function targets(d,mode,demands){
 validate(d);
 if(!["land","water","mixed","park"].includes(mode)||!Array.isArray(demands)||demands.length!==6||demands.some(x=>!Number.isFinite(x)||x<0||x>1))throw new RangeError("invalid mode or demand");
 const weights={land:1,water:.75,mixed:.5,park:0};
 return demands.map((v,i)=>{const s=d.segments[i];return s.min+(s.max-s.min)*weights[mode]*v;});
}

function tick(d,state,goal,{dt=.1,jammed=[],jamLimit=3,powered=true}={}){
 positions(d,state.radial);positions(d,goal);
 if(!Number.isFinite(dt)||dt<=0||dt>1||!Number.isInteger(jamLimit)||jamLimit<1||jamLimit>100||typeof powered!=="boolean"||!Array.isArray(jammed)||jammed.some(i=>!Number.isInteger(i)||i<0||i>5))throw new RangeError("invalid step");
 const base={...state,radial:[...state.radial],misses:[...state.misses],elapsed:state.elapsed+dt,steps:state.steps+1};
 if(state.latched)return base;
 if(!powered)return {...base,latched:{reason:"power_cut"}};
 const requested=state.radial.map((r,i)=>{const max=d.segments[i].rate*dt;return Math.max(r-max,Math.min(r+max,goal[i]));});
 // Both the commanded move and simulated jam outcome are checked before any motion is committed.
 const commanded=sweep(d,state.radial,requested);
 if(!commanded.clear)return {...base,latched:{reason:"command_clearance",worst:commanded.worst}};
 const actual=requested.map((r,i)=>jammed.includes(i)?state.radial[i]:r);
 const observed=sweep(d,state.radial,actual);
 if(!observed.clear)return {...base,latched:{reason:"observed_clearance",worst:observed.worst}};
 const misses=actual.map((r,i)=>Math.abs(requested[i]-r)>1e-10?state.misses[i]+1:0);
 const stuck=misses.findIndex(n=>n>=jamLimit);
 const work=actual.reduce((sum,r,i)=>sum+d.segments[i].resistance*Math.abs(r-state.radial[i]),state.work);
 return {...base,radial:actual,misses,work,minGap:Math.min(state.minGap,observed.minGap),latched:stuck<0?null:{reason:"jam",segment:stuck}};
}

function experiment({mode="land",demands=[1,.5,.8,.2,1,.4],jammed=[],cutoffStep=-1,steps=60,dt=.1}={}){
 const d=defaultDesign(),goal=targets(d,mode,demands);
 if(!Number.isInteger(steps)||steps<1||steps>10000||!Number.isInteger(cutoffStep)||cutoffStep< -1)throw new RangeError("invalid experiment");
 let state=initial(d,d.segments.map(s=>s.min)),firstLatch=null;
 for(let i=0;i<steps;i++){
 state=tick(d,state,goal,{dt,jammed,powered:cutoffStep<0||i<cutoffStep});
 if(state.latched&&!firstLatch)firstLatch={step:i+1,time:state.elapsed,...state.latched};
 }
 return {design:d,mode,goal,final:state,firstLatch,reached:goal.every((v,i)=>Math.abs(v-state.radial[i])<1e-9)};
}

export {defaultDesign,sweep,initial,targets,tick,experiment};
