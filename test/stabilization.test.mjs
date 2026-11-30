import {test} from 'node:test';
import {settings,dynamics,run} from '../src/stabilization.mjs';
function cases(api){
 const {settings,dynamics,run}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(x,y,t=1e-8)=>ok(Math.abs(x-y)<t);
 const reject=fn=>{let r=false;try{fn()}catch(e){r=e instanceof RangeError}ok(r)};
 return [
 ["equal opposite actuator reaction in uncoupled circular limit",()=>{const p=settings({amplitude:0,offset:0,bearingDamping:0,drive:2});const r=dynamics([0,0,0,0,0,0,0],p);near(r.derivative[1],2/13);near(r.derivative[3],-2);near(13*r.derivative[1]+r.derivative[3],0)}],
 ["circular rest equilibrium",()=>{const r=run({amplitude:0,drive:0});near(r.distance,0);near(r.peakTilt,0)}],
 ["gravity restores a displaced cabin without power",()=>{const p=settings({amplitude:0,powered:0,bearingDamping:0});const r=dynamics([0,0,.2,0,0,0,0],p);ok(r.derivative[3]<0);near(r.u,0)}],
 ["unpowered conservative coupled energy",()=>{const r=run({powered:0,bearingDamping:0,b0:.2,w0:.4});ok(r.status==="completed");near(r.energyChange,0,1e-7);near(r.work,0)}],
 ["passive bearing loss accounted",()=>{const r=run({powered:0,b0:.2,w0:.4});ok(r.status==="completed"&&r.bearingLoss>0);near(r.energyChange,-r.bearingLoss,1e-7)}],
 ["active reaction and energy balance",()=>{const r=run({kp:12,kd:5});ok(r.status==="completed"&&r.peakEnergyResidual<1e-7&&r.peakTorque<=8);ok(r.peakTilt>0)}],
 ["feedback comparison on declared scenario",()=>{const a=run(),b=run({kp:12,kd:5});ok(a.status==="completed"&&b.status==="completed"&&b.peakTilt<a.peakTilt&&b.rmsTilt<a.rmsTilt)}],
 ["actuator saturation",()=>{const p=settings({drive:100,maxTorque:2});near(dynamics([0,0,0,0,0,0,0],p).u,2)}],
 ["power disabled overrides drive and feedback",()=>{const p=settings({powered:0,drive:100,kp:100,kd:100});near(dynamics([0,0,.5,1,0,0,0],p).u,0)}],
 ["zero friction stops invalid rolling",()=>{const r=run({amplitude:0,offset:0,friction:0});ok(r.failure.reason==="friction_exceeded"&&r.time===0)}],
 ["loss of contact stops",()=>{const r=run({w0:20});ok(r.failure.reason==="contact_lost"&&r.time===0)}],
 ["time refinement",()=>{const a=run({kp:12,kd:5,dt:.01}),b=run({kp:12,kd:5,dt:.005});ok(a.status==="completed"&&b.status==="completed");near(a.cabinAngle,b.cabinAngle,1e-6);near(a.distance,b.distance,1e-6)}],
 ["invalid settings",()=>{for(const p of [{offset:1},{amplitude:.15},{cabinInertia:0},{powered:2},{dt:0},{kp:-1},{drive:Infinity}])reject(()=>run(p))}],
 ["deterministic report",()=>ok(JSON.stringify(run())===JSON.stringify(run()))]
 ];
}
for(const [name,fn] of cases({settings,dynamics,run}))test(name,fn);
