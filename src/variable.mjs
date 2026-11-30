function settings(input={}){
 const p={radius:.5,baseMass:68,cabinMass:100,segmentMass:2,shellInertia:8,cabinInertia:12,offset:.12,gravity:9.81,rho:1000,footprint:.075,minRadius:.6,maxRadius:.82,margin:.01,outerLimit:.95,waterLevel:0,bedHeight:-10,slope:0,groundK:40000,groundDamping:600,friction:.5,slipScale:.05,paddleDrag:9,wetBand:.04,hullDrag:35,bearingDamping:1,drive:8,kp:30,kd:12,maxTorque:25,radialK:3000,radialD:100,maxForce:500,powered:1,dt:.002,duration:4,x0:0,z0:.11,u0:0,j0:0,q0:0,w0:0,b0:0,v0:0,r0:Array(6).fill(.71),rd0:Array(6).fill(0),goal:[.74,.68,.74,.68,.74,.68],...input};
 for(const [k,v] of Object.entries(p))if(!["r0","rd0","goal"].includes(k)&&!Number.isFinite(v))throw new RangeError("invalid "+k);
 for(const k of ["r0","rd0","goal"])if(!Array.isArray(p[k])||p[k].length!==6||!p[k].every(Number.isFinite))throw new RangeError("invalid "+k);
 if(p.radius<=0||p.baseMass<=0||p.cabinMass<=0||p.segmentMass<=0||p.shellInertia<=0||p.cabinInertia<=0||p.offset<0||p.offset>=p.radius||p.gravity<=0||p.rho<=0||p.footprint<=0||p.margin<0||p.minRadius<=p.radius+p.footprint+p.margin||p.minRadius<=2*p.footprint+p.margin||p.maxRadius<p.minRadius||p.maxRadius+p.footprint+p.margin>=p.outerLimit||p.groundK<=0||p.groundDamping<0||p.friction<0||p.slipScale<=0||p.paddleDrag<0||p.wetBand<=0||p.hullDrag<0||p.bearingDamping<0||p.kp<0||p.kd<0||p.maxTorque<=0||p.radialK<0||p.radialD<0||p.maxForce<=0||![0,1].includes(p.powered)||p.dt<=0||p.duration<=0||p.duration/p.dt>20000||[...p.r0,...p.goal].some(r=>r<p.minRadius||r>p.maxRadius))throw new RangeError("invalid parameters or all-state clearance");
 return p;
}

function solve(A,f){
 const n=f.length,a=A.map((row,i)=>[...row,f[i]]);
 for(let i=0;i<n;i++){
 let pivot=i;for(let j=i+1;j<n;j++)if(Math.abs(a[j][i])>Math.abs(a[pivot][i]))pivot=j;
 [a[i],a[pivot]]=[a[pivot],a[i]];
 if(!(Math.abs(a[i][i])>1e-12))throw new RangeError("singular mass matrix");
 for(let j=i+1;j<n;j++){const k=a[j][i]/a[i][i];for(let c=i;c<=n;c++)a[j][c]-=k*a[i][c];}
 }
 const x=Array(n).fill(0);
 for(let i=n-1;i>=0;i--){let s=a[i][n];for(let j=i+1;j<n;j++)s-=a[i][j]*x[j];x[i]=s/a[i][i];}
 return x;
}

function water(z,p){
 const R=p.radius,d=p.waterLevel-z+R,a=Math.max(0,Math.min(2*R,d)),volume=Math.PI*a*a*(R-a/3),full=4*Math.PI*R**3/3;
 return {volume,full,force:p.rho*p.gravity*volume,potential:p.rho*p.gravity*(Math.PI*(R*a**3/3-a**4/12)+full*Math.max(0,d-2*R))};
}

function dynamics(y,p,radialSupport,restraint,includeMass=false){
 const n=10,q=y.slice(0,n),v=y.slice(n,2*n),[x,z,phi,b]=q,[u,j,w,bd]=v;
 const A=Array.from({length:n},()=>Array(n).fill(0)),F=Array(n).fill(0),zero=()=>Array(n).fill(0),dot=(a,b)=>a.reduce((s,k,i)=>s+k*b[i],0);
 let supportLoss=0,peakSupportForce=0,peakStopForce=0,radialBrakeLoss=0,rotorBrakeLoss=0,peakBrakeForce=0,brakeTorque=0,disabledMotorWork=0;
 let E=0,groundLoss=0,fluidLoss=0,maxPen=0,contactCount=0,wetCount=0,rotorInertia=p.shellInertia,radialWork=0;
 const k=Math.hypot(1,p.slope),nx=-p.slope/k,nz=1/k,tx=1/k,tz=p.slope/k;
 function point(m,px,pz,Jx,Jz,biasX,biasZ){
 const vx=dot(Jx,v),vz=dot(Jz,v);
 E+=.5*m*(vx*vx+vz*vz)+m*p.gravity*pz;
 for(let i=0;i<n;i++){F[i]-=m*(Jx[i]*biasX+Jz[i]*(biasZ+p.gravity));for(let j=0;j<n;j++)A[i][j]+=m*(Jx[i]*Jx[j]+Jz[i]*Jz[j]);}
 return {px,pz,vx,vz,Jx,Jz};
 }
 function force(o,fx,fz){for(let i=0;i<n;i++)F[i]+=o.Jx[i]*fx+o.Jz[i]*fz;}
 function ground(o,r){
 const pen=Math.max(0,r-nx*o.px-nz*(o.pz-p.bedHeight)),vn=nx*o.vx+nz*o.vz,slip=tx*o.vx+tz*o.vz-r*w;
 const damper=pen>0?p.groundDamping*Math.max(0,-vn):0,N=p.groundK*pen+damper,ft=-p.friction*N*Math.tanh(slip/p.slipScale);
 force(o,N*nx+ft*tx,N*nz+ft*tz);F[2]-=r*ft;
 E+=.5*p.groundK*pen*pen;groundLoss-=ft*slip+damper*vn;maxPen=Math.max(maxPen,pen);if(N>0)contactCount++;
 }
 function jac(){const Jx=zero(),Jz=zero();Jx[0]=1;Jz[1]=1;return [Jx,Jz];}
 const [Jx,Jz]=jac(),shell=point(p.baseMass,x,z,Jx,Jz,0,0);
 A[2][2]+=p.shellInertia;A[3][3]+=p.cabinInertia;E+=.5*p.shellInertia*w*w+.5*p.cabinInertia*bd*bd;
 const [Cx,Cz]=jac(),l=p.offset,s=Math.sin(b),c=Math.cos(b);Cx[3]=-l*c;Cz[3]=l*s;
 point(p.cabinMass,x-l*s,z-l*c,Cx,Cz,l*s*bd*bd,l*c*bd*bd);
 const h=water(z,p),drag=p.hullDrag*h.volume/h.full*Math.hypot(u,j);
 force(shell,-drag*u,h.force-drag*j);E+=h.potential;fluidLoss+=drag*(u*u+j*j);ground(shell,p.radius);
 for(let i=0;i<6;i++){
 const a=phi%(2*Math.PI)+i*Math.PI/3,r=q[i+4],rd=v[i+4],ex=-Math.sin(a),ez=-Math.cos(a),hx=-Math.cos(a),hz=Math.sin(a);
 const [X,Z]=jac();X[2]=r*hx;Z[2]=r*hz;X[i+4]=ex;Z[i+4]=ez;
 const o=point(p.segmentMass,x+r*ex,z+r*ez,X,Z,-r*w*w*ex+2*rd*w*hx,-r*w*w*ez+2*rd*w*hz);
 rotorInertia+=p.segmentMass*r*r;ground(o,p.footprint);
 const wet=Math.max(0,Math.min(1,(p.waterLevel-o.pz)/p.wetBand)),d=p.paddleDrag*wet*Math.hypot(o.vx,o.vz);
 force(o,-d*o.vx,-d*o.vz);fluidLoss+=d*(o.vx*o.vx+o.vz*o.vz);wetCount+=wet;
 const disabled=restraint?.disabledSegment===i||restraint?.disabledSegments?.includes(i);
 const radial=p.powered&&!disabled?Math.max(-p.maxForce,Math.min(p.maxForce,p.radialK*(p.goal[i]-r)-p.radialD*rd)):0;
 F[i+4]+=radial;radialWork+=radial*rd;
 if(restraint){const f=restraint.radialBrake(i,rd);F[i+4]+=f;radialBrakeLoss-=f*rd;peakBrakeForce=Math.max(peakBrakeForce,Math.abs(f));if(disabled)disabledMotorWork+=radial*rd;}
 if(radialSupport){const s=radialSupport(r,rd,p,i);F[i+4]+=s.force;E+=s.potential;supportLoss+=s.loss;peakSupportForce=Math.max(peakSupportForce,Math.abs(s.force));peakStopForce=Math.max(peakStopForce,s.stopForce);}
 }
 const motor=p.powered?Math.max(-p.maxTorque,Math.min(p.maxTorque,p.drive+p.kp*Math.sin(b)+p.kd*bd)):0,tau=motor-p.bearingDamping*(w-bd);
 F[2]+=tau;F[3]-=tau;
 if(restraint){brakeTorque=restraint.rotorBrake(w-bd);F[2]+=brakeTorque;F[3]-=brakeTorque;rotorBrakeLoss=-brakeTorque*(w-bd);}
 const acc=solve(A,F),derivative=[...v,...acc,motor*(w-bd),radialWork,groundLoss,fluidLoss,p.bearingDamping*(w-bd)**2];
 if(radialSupport)derivative.push(supportLoss);
 if(restraint){if(!radialSupport)throw new RangeError('restraint requires radial support');derivative.push(radialBrakeLoss,rotorBrakeLoss,disabledMotorWork);}
 if(![E,...derivative].every(Number.isFinite))throw new RangeError("nonfinite dynamics");
 return {derivative,E,...(includeMass?{massMatrix:A}:{}),rotorInertia,maxPen,contactCount,wetCount,...(radialSupport?{peakSupportForce,peakStopForce}:{}),...(restraint?{peakBrakeForce,brakeTorque}:{}),mode:contactCount>0?(h.volume>0||wetCount>0?"mixed":"land"):(h.volume>0||wetCount>0?"water":"air")};
}

function run(input={}){
 const p=settings(input),mass=p.baseMass+p.cabinMass+6*p.segmentMass,capacity=p.rho*4*Math.PI*p.radius**3/3;
 if(!(capacity>mass))return {status:"refused_no_positive_reserve",mass,capacity};
 let y=[p.x0,p.z0,p.q0,p.b0,...p.r0,p.u0,p.j0,p.w0,p.v0,...p.rd0,0,0,0,0,0],t=0,steps=0;
 const first=dynamics(y,p),modes=[{time:0,mode:first.mode}];let failure=null,minInertia=first.rotorInertia,maxInertia=minInertia,peakTilt=Math.abs(p.b0),peakResidual=0,maxPen=first.maxPen,minRadius=Math.min(...p.r0),maxRadius=Math.max(...p.r0);
 const add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 function inspect(s,time,stage){
 if(s.slice(4,10).some(r=>r<p.minRadius||r>p.maxRadius)){failure={time,stage,reason:"stroke_limit"};return null;}
 return dynamics(s,p);
 }
 for(let i=0;i<Math.ceil(p.duration/p.dt);i++){
 const next=Math.min(p.duration,(i+1)*p.dt),dt=next-t;if(dt<=0)break;
 const a=inspect(y,t,"k1");if(!a)break;
 const yb=add(y,a.derivative,dt/2),b=inspect(yb,t+dt/2,"k2");if(!b)break;
 const yc=add(y,b.derivative,dt/2),c=inspect(yc,t+dt/2,"k3");if(!c)break;
 const yd=add(y,c.derivative,dt),d=inspect(yd,next,"k4");if(!d)break;
 const z=y.map((v,i)=>v+dt*(a.derivative[i]+2*b.derivative[i]+2*c.derivative[i]+d.derivative[i])/6),e=inspect(z,next,"endpoint");if(!e)break;
 for(const [s,o] of [[y,a],[yb,b],[yc,c],[yd,d],[z,e]]){
 minInertia=Math.min(minInertia,o.rotorInertia);maxInertia=Math.max(maxInertia,o.rotorInertia);peakTilt=Math.max(peakTilt,Math.abs(s[3]));maxPen=Math.max(maxPen,o.maxPen);minRadius=Math.min(minRadius,...s.slice(4,10));maxRadius=Math.max(maxRadius,...s.slice(4,10));
 }
 y=z;t=next;steps++;if(e.mode!==modes.at(-1).mode)modes.push({time:t,mode:e.mode});
 peakResidual=Math.max(peakResidual,Math.abs(e.E-first.E-y[20]-y[21]+y[22]+y[23]+y[24]));
 }
 const end=dynamics(y,p);
 return {status:failure?"constraint_failed":"completed_idealized",failure,time:t,steps,distance:y[0]-p.x0,height:y[1],shellAngle:y[2],cabinAngle:y[3],radii:y.slice(4,10),radialRates:y.slice(14,20),minRadius,maxRadius,minInertia,maxInertia,peakTilt,maxPenetration:maxPen,modes,rotorWork:y[20],radialWork:y[21],groundLoss:y[22],fluidLoss:y[23],bearingLoss:y[24],energyChange:end.E-first.E,peakEnergyResidual:peakResidual};
}

export {settings,solve,water,dynamics,run};
