import {test} from 'node:test';
import {config,support,simulate} from '../src/contact.mjs';
function cases(api){
 const {config,support,simulate}=api,check=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>check(Math.abs(a-b)<t);
 const reject=fn=>{let ok=false;try{fn()}catch(e){ok=e instanceof RangeError}check(ok)};
 return [
 ["circle analytic torque acceleration",()=>{const r=simulate({amplitude:0,damping:0});check(r.status==="completed");near(r.omega,4/15);near(r.distance,4/15);near(r.energyChange,r.work);near(r.heightRipple,0)}],
 ["circle coasts without loss",()=>{const r=simulate({amplitude:0,torque:0,damping:0,omega:1});near(r.distance,2);near(r.omega,1);near(r.energyChange,0)}],
 ["sixfold support periodicity and convexity",()=>{const p=config();for(let i=0;i<100;i++){const a=support(i/10,p),b=support(i/10+Math.PI/3,p);near(a.h,b.h);check(a.h+a.hpp>0)}}],
 ["gravity and energy closure on lobes",()=>{const r=simulate({angle:.1,torque:0,damping:0});check(r.status==="completed"&&Math.abs(r.distance)>0.01);near(r.energyChange,0,1e-6)}],
 ["damping dissipates energy",()=>{const r=simulate({amplitude:0,torque:0,omega:1,damping:2});check(r.dissipation>0&&r.omega<1);near(r.energyChange,-r.dissipation,1e-7)}],
 ["friction failure stops rather than pretending no-slip",()=>{const r=simulate({amplitude:0,friction:0});check(r.failure.reason==="friction_exceeded"&&r.time===0)}],
 ["loss of ground contact stops",()=>{const r=simulate({omega:10});check(r.failure.reason==="contact_lost"&&r.time===0)}],
 ["zero drive circle rests",()=>{const r=simulate({amplitude:0,torque:0});near(r.distance,0);near(r.work,0)}],
 ["timestep refinement",()=>{const a=simulate({dt:.01}),b=simulate({dt:.005}),c=simulate({dt:.0025});check([a,b,c].every(r=>r.status==="completed"));check(Math.abs(b.distance-c.distance)<Math.abs(a.distance-c.distance));near(b.distance,c.distance,1e-6)}],
 ["partial final timestep",()=>{const r=simulate({duration:.013,dt:.005});near(r.time,.013);check(r.acceptedSteps===3)}],
 ["reject nonconvex and invalid settings",()=>{for(const p of [{amplitude:.15},{dt:0},{mass:0},{friction:-1},{duration:100},{torque:Infinity}])reject(()=>simulate(p))}],
 ["default work ledger and reproducibility",()=>{const a=simulate(),b=simulate();check(a.status==="completed"&&a.heightRipple>0&&a.minNormal>0&&a.peakEnergyResidual<1e-6);check(JSON.stringify(a)===JSON.stringify(b))}]
 ];
}
for(const [name,fn] of cases({config,support,simulate}))test(name,fn);
