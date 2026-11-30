function parameters(input={}){
 const p={radius:.5,dryMass:180,ingressMass:0,waterDensity:1000,gravity:9.81,dryOffset:.12,dryInertia:25,ingressInertiaPerKg:.1,thrust:20,appliedMoment:0,dragCoefficient:35,rollDamping:8,dt:.005,duration:10,initialTilt:.25,initialRollRate:0,initialSpeed:0,...input};
 for(const [k,v] of Object.entries(p))if(!Number.isFinite(v))throw new RangeError("nonfinite "+k);
 if(p.radius<=0||p.dryMass<=0||p.ingressMass<0||p.waterDensity<=0||p.gravity<=0||p.dryOffset<0||p.dryOffset>=p.radius||p.dryInertia<=0||p.ingressInertiaPerKg<0||p.dragCoefficient<0||p.rollDamping<0||p.dt<=0||p.duration<=0||p.duration/p.dt>30000)throw new RangeError("invalid marine parameters");
 return p;
}

function capVolume(R,d){
 if(!Number.isFinite(R)||R<=0||!Number.isFinite(d)||d<0||d>2*R)throw new RangeError("invalid spherical cap");
 return Math.PI*d*d*(R-d/3);
}

function hydrostatics(input={}){
 const p=parameters(input),R=p.radius,M=p.dryMass+p.ingressMass,V=4*Math.PI*R**3/3,capacity=p.waterDensity*V,displacement=M/p.waterDensity,reserve=capacity-M;
 const firstMoment=p.dryMass*p.dryOffset,offset=firstMoment/M;
 if(![M,V,capacity,displacement,reserve,firstMoment,offset].every(Number.isFinite)||capacity<=0)throw new RangeError("invalid derived hydrostatics");
 const common={mass:M,fullVolume:V,displacementRequired:displacement,reserveMass:reserve,reserveFraction:reserve/capacity,centerOfMassOffset:offset,rightingStiffness:p.gravity*firstMoment};
 if(reserve<=0)return {...common,status:"no_positive_reserve",draft:null,freeboard:null,displacedVolume:null,buoyantForce:null,waterplaneArea:null};
 let lo=0,hi=2*R;
 for(let i=0;i<80;i++){const mid=(lo+hi)/2;if(capVolume(R,mid)<displacement)lo=mid;else hi=mid;}
 const d=(lo+hi)/2,v=capVolume(R,d);
 return {...common,status:"afloat_static",draft:d,freeboard:2*R-d,displacedVolume:v,buoyantForce:p.waterDensity*p.gravity*v,waterplaneArea:Math.PI*d*(2*R-d)};
}

function rightingMoment(angle,input={}){
 const p=parameters(input);
 if(!Number.isFinite(angle))throw new RangeError("invalid angle");
 return -p.dryMass*p.gravity*p.dryOffset*Math.sin(angle);
}

function motion(y,p){
 const [x,u,b,w]=y,M=p.dryMass+p.ingressMass,L=p.dryMass*p.dryOffset,C=p.dryInertia+p.dryMass*p.dryOffset**2+p.ingressMass*p.ingressInertiaPerKg;
 const s=Math.sin(b),c=Math.cos(b),B=-L*c,drag=p.dragCoefficient*u*Math.abs(u),f=p.thrust-drag-L*s*w*w,g=p.appliedMoment-p.rollDamping*w-p.gravity*L*s,det=M*C-B*B;
 if(!(det>0))throw new RangeError("singular mass matrix");
 const acc=(C*f-B*g)/det,alpha=(M*g-B*f)/det;
 const E=.5*M*u*u+B*u*w+.5*C*w*w-p.gravity*L*c;
 const derivative=[u,acc,w,alpha,p.thrust*u+p.appliedMoment*w,drag*u+p.rollDamping*w*w];
 if(![E,acc,alpha,...derivative].every(Number.isFinite))throw new RangeError("nonfinite marine dynamics");
 return {derivative,E};
}

function voyage(input={}){
 const p=parameters(input),hydro=hydrostatics(p);
 if(hydro.status!=="afloat_static")return {status:"not_simulated_no_positive_reserve",hydro,parameters:p};
 let y=[0,p.initialSpeed,p.initialTilt,p.initialRollRate,0,0],t=0,steps=0,peakTilt=Math.abs(y[2]),peakResidual=0;
 const E0=motion(y,p).E,add=(a,b,k)=>a.map((v,i)=>v+k*b[i]);
 for(let i=0;i<Math.ceil(p.duration/p.dt);i++){
 const next=Math.min(p.duration,(i+1)*p.dt),dt=next-t;if(dt<=0)break;
 const a=motion(y,p).derivative,yb=add(y,a,dt/2),b=motion(yb,p).derivative,yc=add(y,b,dt/2),c=motion(yc,p).derivative,yd=add(y,c,dt),d=motion(yd,p).derivative;
 y=y.map((v,j)=>v+dt*(a[j]+2*b[j]+2*c[j]+d[j])/6);
 const e=motion(y,p).E;peakTilt=Math.max(peakTilt,Math.abs(yb[2]),Math.abs(yc[2]),Math.abs(yd[2]),Math.abs(y[2]));
 peakResidual=Math.max(peakResidual,Math.abs(e-E0-y[4]+y[5]));t=next;steps++;
 }
 const E=motion(y,p).E;
 return {status:"completed_idealized",hydro,parameters:p,time:t,steps,distance:y[0],speed:y[1],finalTilt:y[2],finalRollRate:y[3],peakTilt,work:y[4],dissipation:y[5],energyChange:E-E0,energyResidual:E-E0-y[4]+y[5],peakEnergyResidual:peakResidual};
}

export {parameters,capVolume,hydrostatics,rightingMoment,voyage};
