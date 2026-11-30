function settings(input={}){
 const p={radius:1,amplitude:.02,shellMass:6,cabinMass:4,shellInertia:3,cabinInertia:1,offset:.25,gravity:9.81,friction:.8,bearingDamping:.4,drive:1,kp:0,kd:0,maxTorque:8,powered:1,dt:.002,duration:6,q0:0,w0:0,b0:0,v0:0,...input};
 for(const k of Object.keys(p))if(!Number.isFinite(p[k]))throw new RangeError("nonfinite "+k);
 if(p.radius<=0||p.amplitude<0||p.amplitude>=1/35||p.shellMass<=0||p.cabinMass<=0||p.shellInertia<=0||p.cabinInertia<=0||p.offset<0||p.offset>=p.radius*(1-p.amplitude)||p.gravity<=0||p.friction<0||p.bearingDamping<0||p.kp<0||p.kd<0||p.maxTorque<=0||![0,1].includes(p.powered)||p.dt<=0||p.duration<=0||p.duration/p.dt>30000)throw new RangeError("invalid coupled model parameters");
 return p;
}

function dynamics(y,p){
 const [q,w,b,v]=y, a=6*(q%(Math.PI/3)),h=p.radius*(1+p.amplitude*Math.cos(a)),hp=-6*p.radius*p.amplitude*Math.sin(a),hpp=-36*p.radius*p.amplitude*Math.cos(a);
 const m=p.cabinMass,M=p.shellMass+m,l=p.offset,s=Math.sin(b),c=Math.cos(b);
 const A=p.shellInertia+M*(h*h+hp*hp),B=m*l*(-h*c+hp*s),C=p.cabinInertia+m*l*l;
 const halfAq=M*hp*(h+hpp),Bq=m*l*(-hp*c+hpp*s),Bb=m*l*(h*s+hp*c);
 const command=p.drive+p.kp*s+p.kd*v,u=p.powered?Math.max(-p.maxTorque,Math.min(p.maxTorque,command)):0;
 const tau=u-p.bearingDamping*(w-v);
 const f=tau-halfAq*w*w-Bb*v*v-M*p.gravity*hp;
 const g=-tau-Bq*w*w-m*p.gravity*l*s;
 const det=A*C-B*B;
 if(!(det>0))throw new RangeError("singular mass matrix");
 const qw=(C*f-B*g)/det,bw=(A*g-B*f)/det;
 const ax=h*qw+hp*w*w,ay=hp*qw+hpp*w*w;
 const cx=ax+l*(-c*bw+s*v*v),cy=ay+l*(s*bw+c*v*v);
 const N=p.shellMass*(p.gravity+ay)+m*(p.gravity+cy),F=p.shellMass*ax+m*cx;
 const E=.5*A*w*w+B*w*v+.5*C*v*v+M*p.gravity*h-m*p.gravity*l*c;
 const derivative=[w,qw,v,bw,h*w,u*(w-v),p.bearingDamping*(w-v)**2];
 if(![N,F,E,cx,cy,u,...derivative].every(Number.isFinite))throw new RangeError("nonfinite dynamics");
 return {derivative,E,N,F,cx,cy,u,height:h,status:N<=0?"contact_lost":Math.abs(F)>p.friction*N?"friction_exceeded":"valid"};
}

function run(input={}){
 const p=settings(input);let y=[p.q0,p.w0,p.b0,p.v0,0,0,0],t=0,steps=0;
 const initial=dynamics(y,p);
 let failure=initial.status==="valid"?null:{time:0,stage:"initial",reason:initial.status},peakTilt=Math.abs(y[2]),peakAcceleration=Math.hypot(initial.cx,initial.cy),peakResidual=0,minNormal=initial.N,maxFrictionRatio=initial.N>0?Math.abs(initial.F)/initial.N:null,peakTorque=Math.abs(initial.u),tiltIntegral=0;
 const add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 const inspect=(state,time,stage)=>{const e=dynamics(state,p);if(e.status!=="valid"&&!failure)failure={time,stage,reason:e.status};return e};
 for(let i=0;i<Math.ceil(p.duration/p.dt)&&!failure;i++){
 const next=Math.min(p.duration,(i+1)*p.dt),dt=next-t;if(dt<=0)break;
 const a=inspect(y,t,"k1");if(failure)break;
 const yb=add(y,a.derivative,dt/2),b=inspect(yb,t+dt/2,"k2");if(failure)break;
 const yc=add(y,b.derivative,dt/2),c=inspect(yc,t+dt/2,"k3");if(failure)break;
 const yd=add(y,c.derivative,dt),d=inspect(yd,next,"k4");if(failure)break;
 const z=y.map((v,j)=>v+dt*(a.derivative[j]+2*b.derivative[j]+2*c.derivative[j]+d.derivative[j])/6),e=inspect(z,next,"endpoint");if(failure)break;
 tiltIntegral+=dt*(y[2]**2+2*yb[2]**2+2*yc[2]**2+yd[2]**2)/6;
 for(const [s,k] of [[y,a],[yb,b],[yc,c],[yd,d],[z,e]]){
 peakTilt=Math.max(peakTilt,Math.abs(s[2]));peakAcceleration=Math.max(peakAcceleration,Math.hypot(k.cx,k.cy));minNormal=Math.min(minNormal,k.N);maxFrictionRatio=Math.max(maxFrictionRatio,Math.abs(k.F)/k.N);peakTorque=Math.max(peakTorque,Math.abs(k.u));
 }
 y=z;t=next;steps++;peakResidual=Math.max(peakResidual,Math.abs(e.E-initial.E-y[5]+y[6]));
 }
 const final=dynamics(y,p);
 return {parameters:p,status:failure?"constraint_failed":"completed",failure,time:t,acceptedSteps:steps,shellAngle:y[0],shellRate:y[1],cabinAngle:y[2],cabinRate:y[3],distance:y[4],work:y[5],bearingLoss:y[6],energyChange:final.E-initial.E,energyResidual:final.E-initial.E-y[5]+y[6],peakEnergyResidual:peakResidual,peakTilt,rmsTilt:t>0?Math.sqrt(tiltIntegral/t):null,peakCabinAcceleration:peakAcceleration,peakTorque,minNormal,maxFrictionRatio};
}

export {settings,dynamics,run};
