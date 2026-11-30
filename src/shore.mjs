function settings(input={}){
 const p={radius:.5,shellMass:80,cabinMass:100,offset:.12,shellInertia:8,cabinInertia:12,gravity:9.81,waterDensity:1000,slope:-.25,bedHeight:.25,waterLevel:0,groundK:40000,groundDamping:600,friction:.5,slipScale:.05,paddleArea:.015,paddleCd:1.2,wetBand:.04,hullDrag:35,bearingDamping:1,drive:8,kp:30,kd:12,maxTorque:25,cutoff:-1,dt:.002,duration:12,x0:0,u0:0,z0:0,verticalSpeed0:0,q0:0,w0:0,b0:0,v0:0,autoPlace:1,...input};
 for(const [k,v] of Object.entries(p))if(!Number.isFinite(v))throw new RangeError("nonfinite "+k);
 if(p.radius<=0||p.shellMass<=0||p.cabinMass<=0||p.offset<0||p.offset>=p.radius||p.shellInertia<=0||p.cabinInertia<=0||p.gravity<=0||p.waterDensity<=0||p.groundK<=0||p.groundDamping<0||p.friction<0||p.slipScale<=0||p.paddleArea<0||p.paddleCd<0||p.wetBand<=0||p.hullDrag<0||p.bearingDamping<0||p.kp<0||p.kd<0||p.maxTorque<=0||(p.cutoff<0&&p.cutoff!==-1)||p.dt<=0||p.duration<=0||p.duration/p.dt>30000||![0,1].includes(p.autoPlace))throw new RangeError("invalid shore parameters");
 return p;
}

function water(z,p){
 const R=p.radius,d=p.waterLevel-z+R,a=Math.max(0,Math.min(2*R,d)),volume=Math.PI*a*a*(R-a/3),full=4*Math.PI*R**3/3;
 const potential=p.waterDensity*p.gravity*(Math.PI*(R*a**3/3-a**4/12)+full*Math.max(0,d-2*R));
 return {depth:a,volume,fraction:volume/full,buoyancy:p.waterDensity*p.gravity*volume,potential};
}

function loads(y,p){
 const [x,u,z,j,q,w]=y,R=p.radius,k=Math.hypot(1,p.slope),nx=-p.slope/k,nz=1/k,tx=1/k,tz=p.slope/k;
 const penetration=Math.max(0,R-(nx*x+nz*(z-p.bedHeight))),vn=nx*u+nz*j,slip=tx*u+tz*j-R*w;
 const damper=penetration>0?p.groundDamping*Math.max(0,-vn):0,N=p.groundK*penetration+damper,Ft=-p.friction*N*Math.tanh(slip/p.slipScale);
 const h=water(z,p);let fx=N*nx+Ft*tx,fz=N*nz+Ft*tz+h.buoyancy,Q=-R*Ft,paddleLoss=0,paddleFx=0,paddleQ=0;
 for(let i=0;i<6;i++){
 const a=q%(2*Math.PI)+i*Math.PI/3,c=Math.cos(a),s=Math.sin(a),wet=Math.max(0,Math.min(1,(p.waterLevel-z+R*c)/p.wetBand)),vt=-u*c+j*s+R*w,ft=-.5*p.waterDensity*p.paddleCd*p.paddleArea*wet*vt*Math.abs(vt);
 fx-=c*ft;fz+=s*ft;Q+=R*ft;paddleFx-=c*ft;paddleQ+=R*ft;paddleLoss-=ft*vt;
 }
 const drag=p.hullDrag*h.fraction*Math.hypot(u,j);fx-=drag*u;fz-=drag*j;
 return {fx,fz,Q,N,penetration,slip,Ft,paddleFx,paddleQ,h,groundLoss:-Ft*slip-damper*vn,paddleLoss,hullLoss:drag*(u*u+j*j),groundPotential:.5*p.groundK*penetration**2,mode:N>0?(h.volume>0?"mixed":"land"):(h.volume>0?"water":"air")};
}

function dynamics(y,p,powered){
 const [x,u,z,j,q,w,b,v]=y,M=p.shellMass+p.cabinMass,L=p.cabinMass*p.offset,C=p.cabinInertia+p.cabinMass*p.offset**2,Bx=-L*Math.cos(b),Bz=L*Math.sin(b),l=loads(y,p);
 const motor=powered?Math.max(-p.maxTorque,Math.min(p.maxTorque,p.drive+p.kp*Math.sin(b)+p.kd*v)):0,tau=motor-p.bearingDamping*(w-v);
 const f=l.fx-L*Math.sin(b)*v*v,g=l.fz-M*p.gravity-L*Math.cos(b)*v*v,h=-tau-p.gravity*L*Math.sin(b);
 const D=C-(Bx*Bx+Bz*Bz)/M;if(!(D>0))throw new RangeError("singular mass matrix");
 const alpha=(h-(Bx*f+Bz*g)/M)/D,ax=(f-Bx*alpha)/M,az=(g-Bz*alpha)/M;
 const E=.5*M*(u*u+j*j)+Bx*u*v+Bz*j*v+.5*C*v*v+.5*p.shellInertia*w*w+M*p.gravity*z-p.gravity*L*Math.cos(b)+l.h.potential+l.groundPotential;
 const derivative=[u,ax,j,az,w,(l.Q+tau)/p.shellInertia,v,alpha,motor*(w-v),l.groundLoss,l.paddleLoss,l.hullLoss,p.bearingDamping*(w-v)**2];
 if(![E,motor,...derivative].every(Number.isFinite))throw new RangeError("nonfinite dynamics");
 return {derivative,E,motor,l};
}

function run(input={}){
 const p=settings(input),M=p.shellMass+p.cabinMass,capacity=p.waterDensity*4*Math.PI*p.radius**3/3;
 if(!(capacity>M))return {status:"refused_no_positive_reserve",capacity,mass:M,parameters:p};
 const k=Math.hypot(1,p.slope),z=p.autoPlace?p.bedHeight+p.slope*p.x0+k*(p.radius-M*p.gravity/(k*p.groundK)):p.z0;
 let y=[p.x0,p.u0,z,p.verticalSpeed0,p.q0,p.w0,p.b0,p.v0,0,0,0,0,0],t=0,steps=0;
 const first=dynamics(y,p,p.cutoff!==0),modes=[{time:0,mode:first.l.mode}],seconds={land:0,mixed:0,water:0,air:0};
 let peakTilt=Math.abs(p.b0),peakPenetration=first.l.penetration,peakResidual=0,postCutoffPeak=p.cutoff===0?Math.abs(p.b0):null,cutoffWork=p.cutoff===0?0:null;
 const add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 while(t<p.duration){
 if(++steps>30002)throw new RangeError("step budget");
 let next=Math.min(p.duration,t+p.dt);
 if(p.cutoff>t&&p.cutoff<next)next=p.cutoff;
 const dt=next-t;if(!(dt>0))throw new RangeError("step stalled");
 const powered=p.cutoff<0||t<p.cutoff,evalAt=y=>dynamics(y,p,powered);
 const a=evalAt(y),yb=add(y,a.derivative,dt/2),b=evalAt(yb),yc=add(y,b.derivative,dt/2),c=evalAt(yc),yd=add(y,c.derivative,dt),d=evalAt(yd);
 const z=y.map((v,i)=>v+dt*(a.derivative[i]+2*b.derivative[i]+2*c.derivative[i]+d.derivative[i])/6),e=evalAt(z);
 seconds[a.l.mode]+=dt;
 for(const [s,o] of [[y,a],[yb,b],[yc,c],[yd,d],[z,e]]){
 peakTilt=Math.max(peakTilt,Math.abs(s[6]));peakPenetration=Math.max(peakPenetration,o.l.penetration);
 if(!powered)postCutoffPeak=Math.max(postCutoffPeak??0,Math.abs(s[6]));
 }
 y=z;t=next;if(t===p.cutoff){cutoffWork=y[8];postCutoffPeak=Math.abs(y[6]);}
 if(e.l.mode!==modes.at(-1).mode)modes.push({time:t,mode:e.l.mode});
 peakResidual=Math.max(peakResidual,Math.abs(e.E-first.E-y[8]+y[9]+y[10]+y[11]+y[12]));
 }
 const last=dynamics(y,p,p.cutoff<0||t<p.cutoff);
 return {status:"completed_idealized",parameters:p,steps,time:t,distance:y[0]-p.x0,height:y[2],speed:y[1],shellAngle:y[4],cabinAngle:y[6],peakTilt,peakPenetration,modeDurations:seconds,transitions:modes,finalMode:last.l.mode,finalImmersion:last.l.h.depth,motorWork:y[8],cutoffWork,postCutoffWork:cutoffWork===null?null:y[8]-cutoffWork,postCutoffPeak,groundLoss:y[9],paddleLoss:y[10],hullLoss:y[11],bearingLoss:y[12],energyChange:last.E-first.E,peakEnergyResidual:peakResidual};
}

export {settings,water,loads,dynamics,run};
