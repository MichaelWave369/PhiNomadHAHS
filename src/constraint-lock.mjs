import {settings,dynamics,solve} from './variable.mjs';
import {support} from './load-bearing.mjs';

function constrain(A,v,index,solve){
 if(!Number.isInteger(index)||index<0||index>=v.length)throw new RangeError("invalid constraint index");
 const axis=v.map((_,i)=>i===index?1:0),response=solve(A,axis);
 if(!(response[index]>0))throw new RangeError("invalid effective mass");
 const reaction=-v[index]/response[index],corrected=v.map((x,i)=>x+response[i]*reaction);
 return {corrected,reaction,removedEnergy:-.5*reaction*v[index]};
}

function lockRun(input={},api,support){
 const p=api.settings({dt:.0005,passiveK:18000,passiveD:100,neutral:.75,stopK:100000,stopD:400,stopBuffer:.035,lockTime:.15025,lockSegment:0,cutoff:-1,impulseLimit:100,forceLimit:10000,...input});
 if(p.passiveK<0||p.passiveD<0||p.neutral<p.minRadius||p.neutral>p.maxRadius||p.stopK<0||p.stopD<0||p.stopBuffer<0||2*p.stopBuffer>=p.maxRadius-p.minRadius||[p.lockTime,p.cutoff].some(t=>t<0&&t!==-1)||!Number.isInteger(p.lockSegment)||p.lockSegment<0||p.lockSegment>=6||p.impulseLimit<0||p.forceLimit<0)throw new RangeError("invalid lock settings");
 const mass=p.baseMass+p.cabinMass+6*p.segmentMass,capacity=p.rho*4*Math.PI*p.radius**3/3;
 if(!(capacity>mass))return {status:"refused_no_positive_reserve",mass,capacity};
 const idx=4+p.lockSegment;
 let y=[p.x0,p.z0,p.q0,p.b0,...p.r0,p.u0,p.j0,p.w0,p.v0,...p.rd0,...Array(9).fill(0)],t=0,steps=0,grid=1,locked=false,engagement=null,failure=null,peakReaction=0,drift=0,peakTilt=Math.abs(p.b0),peakEnergyResidual=0,cutoffWork=p.cutoff===0?[0,0]:null;
 const powered=t=>p.powered===1&&(p.cutoff<0||t<p.cutoff);
 const evalAt=(s,on,hold)=>{
 const d=api.dynamics(s,{...p,powered:on?1:0},support,{disabledSegment:hold?p.lockSegment:-1,radialBrake:()=>0,rotorBrake:()=>0},hold);
 if(hold){
 const c=constrain(d.massMatrix,d.derivative.slice(10,20),idx,api.solve);
 d.derivative.splice(10,10,...c.corrected);d.reaction=c.reaction;
 }else d.reaction=0;
 return d;
 };
 const first=evalAt(y,powered(0),false),modes=[{time:0,mode:first.mode}],add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 function engage(){
 const d=api.dynamics(y,{...p,powered:powered(t)?1:0},support,{disabledSegment:-1,radialBrake:()=>0,rotorBrake:()=>0},true);
 const v=y.slice(10,20),c=constrain(d.massMatrix,v,idx,api.solve);
 const candidate=[...y];candidate.splice(10,10,...c.corrected);
 const after=evalAt(candidate,powered(t),true);
 if(Math.abs(c.reaction)>p.impulseLimit||Math.abs(after.reaction)>p.forceLimit){failure={time:t,stage:"engagement",reason:Math.abs(c.reaction)>p.impulseLimit?"impulse_limit":"reaction_limit",attemptedImpulse:c.reaction,attemptedReaction:after.reaction};return}
 engagement={time:t,radius:y[idx],impulse:c.reaction,energyLoss:c.removedEnergy,measuredEnergyLoss:d.E-after.E,preRate:v[idx],postRate:c.corrected[idx],initialReaction:after.reaction};
 y=candidate;locked=true;peakReaction=Math.abs(after.reaction);
 }
 if(p.lockTime===0)engage();
 while(t<p.duration&&!failure){
 if(steps>20003)throw new RangeError("step budget");
 const gridEnd=Math.min(p.duration,grid*p.dt);let next=gridEnd;
 for(const event of [p.lockTime,p.cutoff])if(event>t&&event<next)next=event;
 const dt=next-t;if(!(dt>0))throw new RangeError("step stalled");
 const on=powered(t);
 function inspect(s,time,stage){
 if(s.slice(4,10).some(r=>r<p.minRadius||r>p.maxRadius)){failure={time,stage,reason:"stroke_limit"};return null}
 const d=evalAt(s,on,locked);
 if(Math.abs(d.reaction)>p.forceLimit){failure={time,stage,reason:"reaction_limit",attemptedReaction:d.reaction};return null}
 return d;
 }
 const a=inspect(y,t,"k1");if(!a)break;
 const yb=add(y,a.derivative,dt/2),b=inspect(yb,t+dt/2,"k2");if(!b)break;
 const yc=add(y,b.derivative,dt/2),c=inspect(yc,t+dt/2,"k3");if(!c)break;
 const yd=add(y,c.derivative,dt),d=inspect(yd,next,"k4");if(!d)break;
 const z=y.map((v,i)=>v+dt*(a.derivative[i]+2*b.derivative[i]+2*c.derivative[i]+d.derivative[i])/6),e=inspect(z,next,"endpoint");if(!e)break;
 for(const [s,o] of [[y,a],[yb,b],[yc,c],[yd,d],[z,e]]){
 peakTilt=Math.max(peakTilt,Math.abs(s[3]));peakReaction=Math.max(peakReaction,Math.abs(o.reaction));if(locked)drift=Math.max(drift,Math.abs(s[idx]-engagement.radius));
 }
 y=z;t=next;steps++;if(next===gridEnd)grid++;if(t===p.cutoff)cutoffWork=[y[20],y[21]];if(t===p.lockTime)engage();
 if(e.mode!==modes.at(-1).mode)modes.push({time:t,mode:e.mode});
 const end=evalAt(y,powered(t),locked);
 if(locked&&!failure&&Math.abs(end.reaction)>p.forceLimit)failure={time:t,stage:"event_boundary",reason:"reaction_limit",attemptedReaction:end.reaction};
 peakReaction=Math.max(peakReaction,Math.abs(end.reaction));
 peakEnergyResidual=Math.max(peakEnergyResidual,Math.abs(end.E-first.E-y[20]-y[21]+y.slice(22,28).reduce((a,b)=>a+b,0)+(engagement?.energyLoss??0)));
 }
 const end=evalAt(y,powered(t),locked);
 peakEnergyResidual=Math.max(peakEnergyResidual,Math.abs(end.E-first.E-y[20]-y[21]+y.slice(22,28).reduce((a,b)=>a+b,0)+(engagement?.energyLoss??0)));
 return {status:failure?"constraint_failed":"completed_idealized",failure,time:t,steps,locked,engagement,peakReaction,drift:locked?drift:null,distance:y[0]-p.x0,speed:y[10],peakTilt,radii:y.slice(4,10),radialRates:y.slice(14,20),modes,rotorWork:y[20],radialWork:y[21],disabledMotorWork:y[28],groundLoss:y[22],fluidLoss:y[23],bearingLoss:y[24],supportLoss:y[25],energyChange:end.E-first.E,peakEnergyResidual,postCutoffWork:cutoffWork?[y[20]-cutoffWork[0],y[21]-cutoffWork[1]]:null};
}

export {constrain};
export function run(input={}){return lockRun(input,{settings,dynamics,solve},support);}
