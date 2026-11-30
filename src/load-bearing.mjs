import {settings,dynamics} from './variable.mjs';

function support(r,rd,p){
 const a=r-p.neutral,lo=Math.max(0,p.minRadius+p.stopBuffer-r),hi=Math.max(0,r-(p.maxRadius-p.stopBuffer));
 const damping=-p.passiveD*rd,lowDamper=lo>0?p.stopD*Math.max(0,-rd):0,highDamper=hi>0?p.stopD*Math.max(0,rd):0;
 const low=p.stopK*lo+lowDamper,high=p.stopK*hi+highDamper;
 return {force:-p.passiveK*a+damping+low-high,potential:.5*p.passiveK*a*a+.5*p.stopK*(lo*lo+hi*hi),loss:p.passiveD*rd*rd-lowDamper*rd+highDamper*rd,stopForce:Math.max(low,high)};
}

function supportedRun(input={},api){
 const p=api.settings({dt:.0005,passiveK:18000,passiveD:100,neutral:.75,stopK:100000,stopD:400,stopBuffer:.035,cutoff:-1,...input});
 if(p.passiveK<0||p.passiveD<0||p.neutral<p.minRadius||p.neutral>p.maxRadius||p.stopK<0||p.stopD<0||p.stopBuffer<0||2*p.stopBuffer>=p.maxRadius-p.minRadius||(p.cutoff<0&&p.cutoff!==-1))throw new RangeError("invalid passive support");
 const mass=p.baseMass+p.cabinMass+6*p.segmentMass,capacity=p.rho*4*Math.PI*p.radius**3/3;
 if(!(capacity>mass))return {status:"refused_no_positive_reserve",mass,capacity};
 let y=[p.x0,p.z0,p.q0,p.b0,...p.r0,p.u0,p.j0,p.w0,p.v0,...p.rd0,0,0,0,0,0,0],t=0,steps=0,cutoffWork=p.cutoff===0?[0,0]:null;
 const evalAt=(s,on)=>api.dynamics(s,{...p,powered:on?1:0},support),onAt=t=>p.powered===1&&(p.cutoff<0||t<p.cutoff);
 const first=evalAt(y,onAt(0)),modes=[{time:0,mode:first.mode}];
 let failure=null,minRadius=Math.min(...p.r0),maxRadius=Math.max(...p.r0),peakTilt=Math.abs(p.b0),peakSupportForce=first.peakSupportForce,peakStopForce=first.peakStopForce,peakPenetration=first.maxPen,peakEnergyResidual=0,grid=1;
 const add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 while(t<p.duration){
 if(steps>20002)throw new RangeError("step budget");
 const gridEnd=Math.min(p.duration,grid*p.dt);let next=gridEnd;
 if(p.cutoff>t&&p.cutoff<next)next=p.cutoff;
 const dt=next-t;if(!(dt>0))throw new RangeError("step stalled");
 const on=onAt(t);
 function inspect(s,time,stage){if(s.slice(4,10).some(r=>r<p.minRadius||r>p.maxRadius)){failure={time,stage,reason:"stroke_limit"};return null;}return evalAt(s,on);}
 const a=inspect(y,t,"k1");if(!a)break;
 const yb=add(y,a.derivative,dt/2),b=inspect(yb,t+dt/2,"k2");if(!b)break;
 const yc=add(y,b.derivative,dt/2),c=inspect(yc,t+dt/2,"k3");if(!c)break;
 const yd=add(y,c.derivative,dt),d=inspect(yd,next,"k4");if(!d)break;
 const z=y.map((v,i)=>v+dt*(a.derivative[i]+2*b.derivative[i]+2*c.derivative[i]+d.derivative[i])/6),e=inspect(z,next,"endpoint");if(!e)break;
 for(const [s,o] of [[y,a],[yb,b],[yc,c],[yd,d],[z,e]]){
 minRadius=Math.min(minRadius,...s.slice(4,10));maxRadius=Math.max(maxRadius,...s.slice(4,10));peakTilt=Math.max(peakTilt,Math.abs(s[3]));peakSupportForce=Math.max(peakSupportForce,o.peakSupportForce);peakStopForce=Math.max(peakStopForce,o.peakStopForce);peakPenetration=Math.max(peakPenetration,o.maxPen);
 }
 y=z;t=next;steps++;if(next===gridEnd)grid++;if(t===p.cutoff)cutoffWork=[y[20],y[21]];
 if(e.mode!==modes.at(-1).mode)modes.push({time:t,mode:e.mode});
 peakEnergyResidual=Math.max(peakEnergyResidual,Math.abs(e.E-first.E-y[20]-y[21]+y[22]+y[23]+y[24]+y[25]));
 }
 const end=evalAt(y,onAt(t));
 return {status:failure?"constraint_failed":"completed_idealized",failure,time:t,steps,distance:y[0]-p.x0,height:y[1],radii:y.slice(4,10),minRadius,maxRadius,peakTilt,peakSupportForce,peakStopForce,peakPenetration,modes,rotorWork:y[20],radialWork:y[21],groundLoss:y[22],fluidLoss:y[23],bearingLoss:y[24],supportLoss:y[25],energyChange:end.E-first.E,peakEnergyResidual,cutoffWork,postCutoffWork:cutoffWork? [y[20]-cutoffWork[0],y[21]-cutoffWork[1]]:null};
}

export {support};
export function run(input={}){return supportedRun(input,{settings,dynamics});}
