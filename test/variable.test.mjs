import {test} from 'node:test';
import {settings,solve,water,dynamics,run} from '../src/variable.mjs';
function cases(api){
 const {settings,water,dynamics,run,solve}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),reject=fn=>{let p=false;try{fn()}catch(e){p=e instanceof RangeError}ok(p)};
 const state=(p)=>[p.x0,p.z0,p.q0,p.b0,...p.r0,p.u0,p.j0,p.w0,p.v0,...p.rd0,0,0,0,0,0];
 return [
 ["linear solver",()=>{const x=solve([[4,1],[1,3]],[9,7]);near(x[0],20/11);near(x[1],19/11)}],
 ["six masses contribute to rotor inertia",()=>{const p=settings(),a=dynamics(state(p),p);near(a.rotorInertia,8+12*.71**2)}],
 ["changing radii changes inertia",()=>{const r=run();ok(r.status==="completed_idealized"&&r.maxInertia-r.minInertia>1e-4);ok(r.radii[0]>r.radii[1])}],
 ["radial motor reaction moves free shell oppositely",()=>{const p=settings({z0:5,drive:0,kp:0,kd:0,bearingDamping:0,goal:[.74,.71,.71,.71,.71,.71]}),a=dynamics(state(p),p);ok(a.derivative[11]>-p.gravity&&a.derivative[14]>0)}],
 ["gravity potential derivative and cap",()=>{const p=settings();near(water(0,p).volume,2*Math.PI*p.radius**3/3);near((water(.1+1e-6,p).potential-water(.1-1e-6,p).potential)/2e-6,-water(.1,p).force,1e-5)}],
 ["individual ground contact loads and dissipation",()=>{const p=settings({bedHeight:0,z0:.78,u0:1,waterLevel:-10}),a=dynamics(state(p),p);ok(a.contactCount===1&&a.maxPen>0&&a.derivative[22]>0)}],
 ["water drag is dissipative",()=>{const p=settings({u0:1,w0:1}),a=dynamics(state(p),p);ok(a.wetCount>0&&a.derivative[23]>0)}],
 ["powered coupled energy ledger",()=>{const r=run();ok(r.status==="completed_idealized"&&r.peakEnergyResidual<.02&&r.fluidLoss>=0&&r.groundLoss>=0&&r.bearingLoss>=0)}],
 ["unpowered work exactly zero",()=>{const r=run({powered:0,duration:.1});near(r.rotorWork,0);near(r.radialWork,0);ok(r.peakEnergyResidual<.02)}],
 ["stroke exit refuses rather than clipping",()=>{const r=run({r0:[.82,.71,.71,.71,.71,.71],rd0:[1,0,0,0,0,0]});ok(r.status==="constraint_failed"&&r.failure.reason==="stroke_limit"&&r.time===0);near(r.radii[0],.82)}],
 ["overweight refuses",()=>ok(run({cabinMass:600}).status==="refused_no_positive_reserve")],
 ["all-state clearance rejects unsafe design",()=>{reject(()=>settings({minRadius:.58}));reject(()=>settings({maxRadius:.9}));reject(()=>settings({goal:[1,1,1,1,1,1]}))}],
 ["timestep refinement",()=>{const a=run(),b=run({dt:.001});ok(a.status==="completed_idealized"&&b.status==="completed_idealized");near(a.distance,b.distance,.001);near(a.cabinAngle,b.cabinAngle,.001)}],
 ["deterministic output",()=>ok(JSON.stringify(run())===JSON.stringify(run()))]
 ];
}
for(const [name,fn] of cases({settings,solve,water,dynamics,run}))test(name,fn);
