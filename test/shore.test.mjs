import {test} from 'node:test';
import {settings,water,loads,dynamics,run} from '../src/shore.mjs';
function cases(api){
 const {settings,water,loads,dynamics,run}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),reject=fn=>{let pass=false;try{fn()}catch(e){pass=e instanceof RangeError}ok(pass)};
 return [
 ["cap volume and buoyancy potential gradient",()=>{const p=settings();near(water(1,p).volume,0);near(water(0,p).volume,2*Math.PI*p.radius**3/3);near(water(-1,p).volume,4*Math.PI*p.radius**3/3);for(const z of [-1,-.3,.1,.6])near((water(z+1e-6,p).potential-water(z-1e-6,p).potential)/2e-6,-water(z,p).buoyancy,1e-5)}],
 ["ground friction opposes slip and torque",()=>{const p=settings({slope:0,bedHeight:0,waterLevel:-2});const a=loads([0,1,.49,0,0,0],p);ok(a.N>0&&a.Ft<0&&a.Q>0&&a.groundLoss>0);const b=loads([0,1,.49,0,0,2],p);near(b.slip,0);near(b.Ft,0)}],
 ["fluid power includes vertical motion",()=>{const p=settings({bedHeight:-10,hullDrag:0});const y=[0,.4,.1,-.3,.2,2],a=loads(y,p);near(a.fx*y[1]+(a.fz-a.h.buoyancy)*y[3]+a.Q*y[5],-a.paddleLoss);ok(a.paddleLoss>=0)}],
 ["dry ground equilibrium",()=>{const r=run({slope:0,waterLevel:-10,drive:0});near(r.distance,0);near(r.peakTilt,0);ok(r.finalMode==="land")}],
 ["static flotation equilibrium",()=>{const p=settings({bedHeight:-10,drive:0});let lo=-p.radius,hi=p.radius;for(let i=0;i<60;i++){const z=(lo+hi)/2;if(water(z,p).buoyancy>(p.shellMass+p.cabinMass)*p.gravity)lo=z;else hi=z}const r=run({...p,autoPlace:0,z0:(lo+hi)/2});near(r.distance,0);near(r.height,(lo+hi)/2);ok(r.finalMode==="water")}],
 ["same state trajectory crosses three media",()=>{const r=run();ok(r.transitions.map(x=>x.mode).join(",")==="land,mixed,water");ok(r.modeDurations.mixed>0&&r.distance>0&&r.finalMode==="water");near(Object.values(r.modeDurations).reduce((a,b)=>a+b,0),r.time)}],
 ["losses nonnegative and energy closes",()=>{const r=run();ok([r.groundLoss,r.paddleLoss,r.hullLoss,r.bearingLoss].every(x=>x>=0));ok(r.peakEnergyResidual<.001);near(r.energyChange-r.motorWork+r.groundLoss+r.paddleLoss+r.hullLoss+r.bearingLoss,0,.001)}],
 ["power cut at non-grid time splits step and stops work",()=>{const r=run({cutoff:3.001});ok(r.cutoffWork!==null&&r.cutoffWork>0&&r.postCutoffPeak!==null);near(r.postCutoffWork,0);ok(r.finalMode==="water")}],
 ["unpowered from start and no free energy",()=>{const r=run({cutoff:0});near(r.motorWork,0);near(r.postCutoffWork,0);ok(r.energyChange<=0&&r.peakEnergyResidual<.001)}],
 ["future cutoff is not reported as reached",()=>{const r=run({duration:.1,cutoff:1});ok(r.cutoffWork===null&&r.postCutoffWork===null&&r.postCutoffPeak===null)}],
 ["cutoff disables actual motor torque",()=>{const p=settings(),y=[0,0,1,0,0,0,.2,.1];near(dynamics(y,p,false).motor,0);ok(Math.abs(dynamics(y,p,true).motor)>0)}],
 ["overweight refuses amphibious scenario",()=>ok(run({cabinMass:500}).status==="refused_no_positive_reserve")],
 ["timestep refinement",()=>{const a=run(),b=run({dt:.001});near(a.distance,b.distance,.001);near(a.peakTilt,b.peakTilt,.001);ok(b.peakEnergyResidual<a.peakEnergyResidual)}],
 ["invalid settings rejected",()=>{for(const p of [{radius:0},{offset:.5},{groundK:0},{slipScale:0},{cutoff:-.5},{dt:0},{paddleArea:-1}])reject(()=>run(p))}],
 ["deterministic result",()=>ok(JSON.stringify(run())===JSON.stringify(run()))]
 ];
}
for(const [name,fn] of cases({settings,water,loads,dynamics,run}))test(name,fn);
