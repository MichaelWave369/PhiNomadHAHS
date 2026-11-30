function config(input={}){
 const p={radius:1,amplitude:.02,mass:10,inertia:5,gravity:9.81,friction:.8,torque:2,damping:.2,dt:.001,duration:2,angle:0,omega:0,...input};
 for(const k of Object.keys(p))if(!Number.isFinite(p[k]))throw new RangeError("nonfinite "+k);
 if(p.radius<=0||p.mass<=0||p.inertia<=0||p.gravity<=0||p.amplitude<0||p.amplitude>=1/35||p.friction<0||p.damping<0||p.dt<=0||p.duration<=0||p.duration/p.dt>20000)throw new RangeError("invalid parameters or nonconvex support");
 return p;
}

function support(q,p){
 const a=6*(q%(Math.PI/3)),r=p.radius,e=p.amplitude;
 return {h:r*(1+e*Math.cos(a)),hp:-6*r*e*Math.sin(a),hpp:-36*r*e*Math.cos(a)};
}

function evaluate(y,p){
 const [q,w]=y,{h,hp,hpp}=support(q,p);
 const M=p.inertia+p.mass*(h*h+hp*hp), halfMp=p.mass*hp*(h+hpp);
 const alpha=(p.torque-p.damping*w-p.mass*p.gravity*hp-halfMp*w*w)/M;
 const ax=h*alpha+hp*w*w,ay=hp*alpha+hpp*w*w;
 const normal=p.mass*(p.gravity+ay),frictionForce=p.mass*ax;
 const energy=.5*M*w*w+p.mass*p.gravity*h;
 const derivative=[w,alpha,h*w,p.torque*w,p.damping*w*w];
 if(![h,hp,hpp,M,alpha,ax,ay,normal,frictionForce,energy,...derivative].every(Number.isFinite))throw new RangeError("nonfinite dynamics");
 const status=normal<=0?"contact_lost":Math.abs(frictionForce)>p.friction*normal?"friction_exceeded":"valid";
 return {derivative,normal,frictionForce,energy,height:h,alpha,status};
}

function simulate(input={}){
 const p=config(input),y0=[p.angle,p.omega,0,0,0],initial=evaluate(y0,p);
 let y=y0,t=0,minNormal=initial.normal,maxFrictionRatio=initial.normal>0?Math.abs(initial.frictionForce)/initial.normal:null,minHeight=initial.height,maxHeight=initial.height,peakResidual=0,steps=0;
 let failure=initial.status==="valid"?null:{time:0,stage:"initial",reason:initial.status};
 const add=(a,b,scale)=>a.map((v,i)=>v+b[i]*scale);
 function inspect(v,time,stage){
 const e=evaluate(v,p);
 if(e.status!=="valid"&&!failure)failure={time,stage,reason:e.status};
 return e;
 }
 const count=Math.ceil(p.duration/p.dt);
 for(let i=0;i<count&&!failure;i++){
 const next=Math.min(p.duration,(i+1)*p.dt),dt=next-t;
 if(dt<=0)break;
 const a=inspect(y,t,"k1"),b=inspect(add(y,a.derivative,dt/2),t+dt/2,"k2"),c=inspect(add(y,b.derivative,dt/2),t+dt/2,"k3"),d=inspect(add(y,c.derivative,dt),next,"k4");
 if(failure)break;
 const candidate=y.map((v,j)=>v+dt*(a.derivative[j]+2*b.derivative[j]+2*c.derivative[j]+d.derivative[j])/6);
 const e=inspect(candidate,next,"endpoint");
 if(failure)break;
 y=candidate;t=next;steps++;
 for(const s of [a,b,c,d,e]){
 minNormal=Math.min(minNormal,s.normal);maxFrictionRatio=Math.max(maxFrictionRatio,Math.abs(s.frictionForce)/s.normal);minHeight=Math.min(minHeight,s.height);maxHeight=Math.max(maxHeight,s.height);
 }
 peakResidual=Math.max(peakResidual,Math.abs(e.energy-initial.energy-y[3]+y[4]));
 }
 const final=evaluate(y,p);
 return {parameters:p,status:failure?"constraint_failed":"completed",failure,acceptedSteps:steps,time:t,angle:y[0],omega:y[1],distance:y[2],work:y[3],dissipation:y[4],energyChange:final.energy-initial.energy,energyResidual:final.energy-initial.energy-y[3]+y[4],peakEnergyResidual:peakResidual,minNormal,maxFrictionRatio,heightRipple:maxHeight-minHeight};
}

export {config,support,simulate};
