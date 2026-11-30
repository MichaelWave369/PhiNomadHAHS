import {settings,dynamics,solve} from './variable.mjs';
import {support} from './load-bearing.mjs';

function project(A,v,indices,solve){
 const n=v.length;
 if(!Array.isArray(indices)||new Set(indices).size!==indices.length||indices.some(i=>!Number.isInteger(i)||i<0||i>=n))throw new RangeError("invalid constraints");
 if(!indices.length)return {corrected:[...v],reactions:[],removedEnergy:0};
 const H=indices.map(i=>solve(A,v.map((_,j)=>j===i?1:0))),G=indices.map(i=>H.map(h=>h[i]));
 const reactions=solve(G,indices.map(i=>-v[i]));
 const corrected=v.map((x,i)=>x+H.reduce((s,h,k)=>s+h[i]*reactions[k],0));
 return {corrected,reactions,removedEnergy:-.5*reactions.reduce((s,r,k)=>s+r*v[indices[k]],0)};
}

function distributedRun(input={},api,support){
 const {supervision=null,events=supervision?[]:[{time:.15025,lock:[0,3]},{time:3,release:[3]}],...params}=input;
 if(supervision&&(typeof supervision.decide!=='function'||!Number.isFinite(supervision.period)||supervision.period<=0||events.length))throw new RangeError('invalid supervision');
 const p=api.settings({dt:.0005,passiveK:18000,passiveD:100,neutral:.75,stopK:100000,stopD:400,stopBuffer:.035,cutoff:-1,impulseLimit:100,forceLimit:10000,releaseLimit:300,...params});
 if(p.passiveK<0||p.passiveD<0||p.neutral<p.minRadius||p.neutral>p.maxRadius||p.stopK<0||p.stopD<0||p.stopBuffer<0||2*p.stopBuffer>=p.maxRadius-p.minRadius||(p.cutoff<0&&p.cutoff!==-1)||[p.impulseLimit,p.forceLimit,p.releaseLimit].some(x=>x<0)||!Array.isArray(events)||events.length>24)throw new RangeError("invalid distributed settings");
 const declared=new Set();
 for(let i=0;i<events.length;i++){
 const e=events[i],l=e?.lock??[],r=e?.release??[];
 if(!e||!Number.isFinite(e.time)||e.time<0||(i&&e.time<=events[i-1].time)||!Array.isArray(l)||!Array.isArray(r)||l.length+r.length===0||new Set([...l,...r]).size!==l.length+r.length||[...l,...r].some(j=>!Number.isInteger(j)||j<0||j>=6)||l.some(j=>declared.has(j))||r.some(j=>!declared.has(j)))throw new RangeError("invalid event schedule");
 l.forEach(j=>declared.add(j));r.forEach(j=>declared.delete(j));
 }
 const mass=p.baseMass+p.cabinMass+6*p.segmentMass,capacity=p.rho*4*Math.PI*p.radius**3/3;
 if(!(capacity>mass))return {status:"refused_no_positive_reserve",mass,capacity};
 let y=[p.x0,p.z0,p.q0,p.b0,...p.r0,p.u0,p.j0,p.w0,p.v0,...p.rd0,...Array(9).fill(0)],t=0,steps=0,grid=1,eventIndex=0,locked=[],disabled=[],anchors={},records=[],failure=null,engagementLoss=0,peakReaction=Array(6).fill(0),peakDrift=Array(6).fill(0),peakTilt=Math.abs(p.b0),peakEnergyResidual=0,cutoffWork=p.cutoff===0?[0,0]:null;
 let trip=null,controlIndex=0,decisions=[],released=[],lockTimes={};
 const powered=t=>!trip&&p.powered===1&&(p.cutoff<0||t<p.cutoff);
 function evalAt(s,on,locks=locked,off=disabled,needMass=false){
 const d=api.dynamics(s,{...p,powered:on?1:0},support,{disabledSegments:off,radialBrake:()=>0,rotorBrake:()=>0},needMass||locks.length>0);
 const c=locks.length?project(d.massMatrix,d.derivative.slice(10,20),locks.map(i=>i+4),api.solve):null;
 if(c)d.derivative.splice(10,10,...c.corrected);
 d.reactions=Object.fromEntries(locks.map((i,k)=>[i,c.reactions[k]]));
 return d;
 }
 const first=evalAt(y,powered(0)),modes=[{time:0,mode:first.mode}],add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 function check(d,time,stage){
 const bad=Object.entries(d.reactions).find(([i,r])=>Math.abs(r)>p.forceLimit);
 if(bad){failure={time,stage,reason:"reaction_limit",segment:Number(bad[0]),attemptedReaction:bad[1]};return false}return true;
 }
 function observe(s,d){
 peakTilt=Math.max(peakTilt,Math.abs(s[3]));
 for(const i of locked){peakReaction[i]=Math.max(peakReaction[i],Math.abs(d.reactions[i]));peakDrift[i]=Math.max(peakDrift[i],Math.abs(s[4+i]-anchors[i]));}
 }
 function event(command){
 const e=command??events[eventIndex++],l=e.lock??[],r=e.release??[],before=evalAt(y,powered(t),locked,disabled,true);
 const bad=r.find(i=>Math.abs(before.reactions[i])>p.releaseLimit);
 if(bad!==undefined){failure={time:t,stage:"release",reason:"release_load",segment:bad,attemptedReaction:before.reactions[bad]};return}
 const nextLocks=[...locked.filter(i=>!r.includes(i)),...l].sort((a,b)=>a-b),nextDisabled=[...new Set([...disabled,...l])].sort((a,b)=>a-b);
 const v=y.slice(10,20),c=l.length?project(before.massMatrix,v,nextLocks.map(i=>i+4),api.solve):{corrected:v,reactions:nextLocks.map(()=>0),removedEnergy:0};
 const candidate=[...y];candidate.splice(10,10,...c.corrected);
 const after=evalAt(candidate,powered(t),nextLocks,nextDisabled);
 const impulseBad=c.reactions.findIndex(x=>Math.abs(x)>p.impulseLimit);
 if(impulseBad>=0){failure={time:t,stage:"engagement",reason:"impulse_limit",segment:nextLocks[impulseBad],attemptedImpulse:c.reactions[impulseBad]};return}
 if(!check(after,t,"event"))return;
 records.push({time:t,lock:[...l],release:[...r],active:nextLocks,disabled:nextDisabled,impulses:Object.fromEntries(nextLocks.map((i,k)=>[i,c.reactions[k]])),energyLoss:c.removedEnergy,measuredEnergyLoss:before.E-after.E,releaseReactions:Object.fromEntries(r.map(i=>[i,before.reactions[i]])),reactions:after.reactions});
 engagementLoss+=c.removedEnergy;y=candidate;locked=nextLocks;disabled=nextDisabled;
 l.forEach(i=>{anchors[i]=y[4+i];lockTimes[i]=t});r.forEach(i=>{delete anchors[i];delete lockTimes[i];if(!released.includes(i))released.push(i)});observe(y,after);
 }
 function control(){
 const d=evalAt(y,powered(t));const action=supervision.decide({time:t,mode:d.mode,tilt:y[3],speed:y[10],power:powered(t),disabled:[...disabled],locked:[...locked],released:[...released],rates:y.slice(14,20),reactions:{...d.reactions},lockAges:Object.fromEntries(locked.map(i=>[i,t-lockTimes[i]]))});
 controlIndex++;if(action.trip&&!trip)trip={time:t,reason:action.reason,work:[y[20],y[21]]};
 disabled=[...new Set([...disabled,...action.disable])].sort((a,b)=>a-b);
 if(decisions.at(-1)?.reason!==action.reason||action.lock.length||action.release.length)decisions.push({time:t,...action});
 if(!trip&&(action.lock.length||action.release.length))event({lock:action.lock,release:action.release});
 }
 if(supervision){if(p.duration/supervision.period>10000)throw new RangeError('control budget');control();}else if(events[0]?.time===0)event();
 while(t<p.duration&&!failure){
 if(steps>(supervision?30026:20026))throw new RangeError("step budget");
 const gridEnd=Math.min(p.duration,grid*p.dt);let next=gridEnd;
 for(const ev of [events[eventIndex]?.time,p.cutoff,supervision?controlIndex*supervision.period:undefined])if(ev>t&&ev<next)next=ev;
 const dt=next-t;if(!(dt>0))throw new RangeError("step stalled");
 const on=powered(t);
 function inspect(s,time,stage){
 if(s.slice(4,10).some(r=>r<p.minRadius||r>p.maxRadius)){failure={time,stage,reason:"stroke_limit"};return null}
 const d=evalAt(s,on);return check(d,time,stage)?d:null;
 }
 const a=inspect(y,t,"k1");if(!a)break;
 const yb=add(y,a.derivative,dt/2),b=inspect(yb,t+dt/2,"k2");if(!b)break;
 const yc=add(y,b.derivative,dt/2),c=inspect(yc,t+dt/2,"k3");if(!c)break;
 const yd=add(y,c.derivative,dt),d=inspect(yd,next,"k4");if(!d)break;
 const z=y.map((v,i)=>v+dt*(a.derivative[i]+2*b.derivative[i]+2*c.derivative[i]+d.derivative[i])/6),end=inspect(z,next,"endpoint");if(!end)break;
 for(const [s,o] of [[y,a],[yb,b],[yc,c],[yd,d],[z,end]])observe(s,o);
 y=z;t=next;steps++;if(t===gridEnd)grid++;if(t===p.cutoff)cutoffWork=[y[20],y[21]];
 if(end.mode!==modes.at(-1).mode)modes.push({time:t,mode:end.mode});
 if(supervision&&t===controlIndex*supervision.period)control();else if(t===events[eventIndex]?.time)event();
 const after=evalAt(y,powered(t));if(!failure&&check(after,t,"event_boundary"))observe(y,after);
 peakEnergyResidual=Math.max(peakEnergyResidual,Math.abs(after.E-first.E-y[20]-y[21]+y.slice(22,28).reduce((a,b)=>a+b,0)+engagementLoss));
 }
 const end=evalAt(y,powered(t));
 peakEnergyResidual=Math.max(peakEnergyResidual,Math.abs(end.E-first.E-y[20]-y[21]+y.slice(22,28).reduce((a,b)=>a+b,0)+engagementLoss));
 return {...(supervision?{decisions,trip,released,postTripWork:trip?[y[20]-trip.work[0],y[21]-trip.work[1]]:null}:{}),status:failure?"constraint_failed":"completed_idealized",failure,time:t,steps,locked,disabled,records,engagementLoss,peakReaction,peakDrift,distance:y[0]-p.x0,speed:y[10],peakTilt,radii:y.slice(4,10),radialRates:y.slice(14,20),modes,rotorWork:y[20],radialWork:y[21],disabledMotorWork:y[28],peakEnergyResidual,postCutoffWork:cutoffWork?[y[20]-cutoffWork[0],y[21]-cutoffWork[1]]:null};
}

export {project};
export function run(input={}){return distributedRun(input,{settings,dynamics,solve},support);}
