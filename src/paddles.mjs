import {hydrostatics} from './marine.mjs';

function settings(input={}){
 const p={radius:.5,shellMass:80,cabinMass:100,ingressMass:0,waterDensity:1000,gravity:9.81,offset:.12,shellInertia:8,cabinInertia:12,ingressInertiaPerKg:.1,paddleRadius:.55,paddleArea:.015,paddleCd:1.2,wetBand:.04,hullDrag:35,bearingDamping:1,drive:8,kp:30,kd:12,maxTorque:25,powered:1,dt:.005,duration:12,q0:0,w0:0,b0:0,v0:0,u0:0,...input};
 for(const [k,v] of Object.entries(p))if(!Number.isFinite(v))throw new RangeError("nonfinite "+k);
 if(p.radius<=0||p.shellMass<=0||p.cabinMass<=0||p.ingressMass<0||p.waterDensity<=0||p.gravity<=0||p.offset<0||p.offset>=p.radius||p.shellInertia<=0||p.cabinInertia<=0||p.ingressInertiaPerKg<0||p.paddleRadius<p.radius||p.paddleArea<0||p.paddleCd<0||p.wetBand<=0||p.hullDrag<0||p.bearingDamping<0||p.kp<0||p.kd<0||p.maxTorque<=0||![0,1].includes(p.powered)||p.dt<=0||p.duration<=0||p.duration/p.dt>30000)throw new RangeError("invalid paddle parameters");
 return p;
}

function flotation(p,hydrostatics){
 return hydrostatics({radius:p.radius,dryMass:p.shellMass+p.cabinMass,ingressMass:p.ingressMass,waterDensity:p.waterDensity,gravity:p.gravity,dryOffset:p.cabinMass*p.offset/(p.shellMass+p.cabinMass)});
}

function paddleLoads(q,w,u,p,draft){
 if(![q,w,u,draft].every(Number.isFinite)||draft<0||draft>2*p.radius)throw new RangeError("invalid paddle state");
 let force=0,torque=0,loss=0,wetCount=0;
 const blades=[];
 for(let i=0;i<6;i++){
 const a=(q%(2*Math.PI))+i*Math.PI/3,c=Math.cos(a),s=Math.sin(a);
 const wet=Math.max(0,Math.min(1,(draft-p.radius+p.paddleRadius*c)/p.wetBand));
 const vt=-u*c+p.paddleRadius*w,ft=-.5*p.waterDensity*p.paddleCd*p.paddleArea*wet*vt*Math.abs(vt);
 const fx=-c*ft,moment=p.paddleRadius*ft,diss=-ft*vt;
 force+=fx;torque+=moment;loss+=diss;wetCount+=wet;
 blades.push({index:i,wet,tangentialSpeed:vt,horizontalForce:fx,verticalForce:s*ft,torque:moment,loss:diss});
 }
 return {force,torque,loss,wetCount,blades};
}

function dynamics(y,p,draft){
 const [x,u,q,w,b,v]=y,M=p.shellMass+p.cabinMass+p.ingressMass,L=p.cabinMass*p.offset,I=p.shellInertia+p.ingressMass*p.ingressInertiaPerKg,C=p.cabinInertia+p.cabinMass*p.offset**2;
 const s=Math.sin(b),B=-L*Math.cos(b),load=paddleLoads(q,w,u,p,draft),drag=p.hullDrag*u*Math.abs(u);
 const motor=p.powered?Math.max(-p.maxTorque,Math.min(p.maxTorque,p.drive+p.kp*s+p.kd*v)):0,tau=motor-p.bearingDamping*(w-v);
 const f=load.force-drag-L*s*v*v,g=-tau-p.gravity*L*s,det=M*C-B*B;
 if(!(det>0))throw new RangeError("singular mass matrix");
 const acc=(C*f-B*g)/det,alpha=(M*g-B*f)/det,shellAlpha=(load.torque+tau)/I;
 const E=.5*M*u*u+B*u*v+.5*C*v*v+.5*I*w*w-p.gravity*L*Math.cos(b);
 const derivative=[u,acc,w,shellAlpha,v,alpha,motor*(w-v),load.loss,drag*u,p.bearingDamping*(w-v)**2,load.force];
 if(![E,motor,load.force,load.torque,load.loss,...derivative].every(Number.isFinite))throw new RangeError("nonfinite paddle dynamics");
 return {derivative,E,motor,load};
}

function run(input,hydrostatics){
 const p=settings(input),hydro=flotation(p,hydrostatics);
 if(hydro.status!=="afloat_static")return {status:"not_simulated_no_positive_reserve",parameters:p,hydro};
 let y=[0,p.u0,p.q0,p.w0,p.b0,p.v0,0,0,0,0,0],t=0,steps=0,peakTilt=Math.abs(p.b0),peakResidual=0,peakTorque=0;
 const evalAt=y=>dynamics(y,p,hydro.draft),initial=evalAt(y),add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 peakTorque=Math.abs(initial.motor);
 for(let i=0;i<Math.ceil(p.duration/p.dt);i++){
 const next=Math.min(p.duration,(i+1)*p.dt),dt=next-t;if(dt<=0)break;
 const a=evalAt(y),yb=add(y,a.derivative,dt/2),b=evalAt(yb),yc=add(y,b.derivative,dt/2),c=evalAt(yc),yd=add(y,c.derivative,dt),d=evalAt(yd);
 const z=y.map((v,j)=>v+dt*(a.derivative[j]+2*b.derivative[j]+2*c.derivative[j]+d.derivative[j])/6),e=evalAt(z);
 peakTilt=Math.max(peakTilt,Math.abs(yb[4]),Math.abs(yc[4]),Math.abs(yd[4]),Math.abs(z[4]));
 peakTorque=Math.max(peakTorque,...[a,b,c,d,e].map(k=>Math.abs(k.motor)));
 y=z;t=next;steps++;peakResidual=Math.max(peakResidual,Math.abs(e.E-initial.E-y[6]+y[7]+y[8]+y[9]));
 }
 const final=evalAt(y);
 return {status:"completed_idealized",parameters:p,hydro,time:t,steps,distance:y[0],speed:y[1],shellAngle:y[2],shellRate:y[3],cabinAngle:y[4],cabinRate:y[5],peakTilt,peakTorque,meanPaddleForce:y[10]/t,motorWork:y[6],paddleLoss:y[7],hullLoss:y[8],bearingLoss:y[9],energyChange:final.E-initial.E,energyResidual:final.E-initial.E-y[6]+y[7]+y[8]+y[9],peakEnergyResidual:peakResidual};
}

export {settings,flotation,paddleLoads,dynamics};
export function paddleVoyage(input={}){return run(input,hydrostatics);}
