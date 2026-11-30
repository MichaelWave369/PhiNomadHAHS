import {test} from 'node:test';
import {settings,flotation,paddleLoads,dynamics,paddleVoyage} from '../src/paddles.mjs';
import {hydrostatics} from '../src/marine.mjs';
function cases(api){
 const {settings,flotation,paddleLoads,dynamics,run,hydrostatics}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t);
 const p=settings(),draft=flotation(p,hydrostatics).draft,go=x=>run(x,hydrostatics);
 const reject=fn=>{let pass=false;try{fn()}catch(e){pass=e instanceof RangeError}ok(pass)};
 return [
 ["sixfold periodic aggregate loads",()=>{const a=paddleLoads(.17,2,.3,p,draft),b=paddleLoads(.17+Math.PI/3,2,.3,p,draft);near(a.force,b.force);near(a.torque,b.torque);near(a.loss,b.loss)}],
 ["rotation produces forward force and opposing fluid torque",()=>{const a=paddleLoads(0,2,0,p,draft),b=paddleLoads(0,-2,0,p,draft);ok(a.force>0&&a.torque<0&&a.loss>0);near(a.force,-b.force);near(a.torque,-b.torque)}],
 ["fluid virtual power equals negative loss",()=>{for(const [q,w,u] of [[.3,2,.4],[.1,-3,1],[.2,0,-1]]){const a=paddleLoads(q,w,u,p,draft);near(a.force*u+a.torque*w,-a.loss);ok(a.loss>=0&&a.blades.every(b=>b.wet>=0&&b.wet<=1))}}],
 ["stationary water and paddles have zero load",()=>{const a=paddleLoads(.1,0,0,p,draft);near(a.force,0);near(a.torque,0);near(a.loss,0)}],
 ["zero paddle area removes hydrodynamic interaction",()=>{const a=paddleLoads(.1,3,1,settings({paddleArea:0}),draft);near(a.force,0);near(a.torque,0);near(a.loss,0)}],
 ["motor reaction equal and opposite in centered lossless limit",()=>{const a=settings({offset:0,paddleArea:0,bearingDamping:0,drive:8});const d=dynamics(Array(11).fill(0),a,draft);near(d.derivative[3]*a.shellInertia,8);near(d.derivative[5]*a.cabinInertia,-8)}],
 ["conservative unpowered coupling",()=>{const r=go({powered:0,paddleArea:0,hullDrag:0,bearingDamping:0,b0:.2,w0:1});near(r.energyChange,0,1e-7);near(r.motorWork,0)}],
 ["powered paddle propulsion from rest",()=>{const r=go({});ok(r.status==="completed_idealized"&&r.distance>0&&r.meanPaddleForce>0&&r.motorWork>0&&r.paddleLoss>0&&r.peakEnergyResidual<1e-4)}],
 ["reversing drive reverses symmetric trajectory",()=>{const a=go({}),b=go({drive:-8});near(a.distance,-b.distance,1e-7);near(a.cabinAngle,-b.cabinAngle,1e-7)}],
 ["unpowered water and bearing losses close ledger",()=>{const r=go({powered:0,w0:2,b0:.2});near(r.motorWork,0);ok(r.paddleLoss>0&&r.bearingLoss>0);near(r.energyChange,-r.paddleLoss-r.hullLoss-r.bearingLoss,1e-5)}],
 ["overloaded hull refuses motion",()=>ok(go({ingressMass:400}).status==="not_simulated_no_positive_reserve")],
 ["bounded torque",()=>{const r=go({drive:100,maxTorque:2});ok(r.peakTorque<=2)}],
 ["timestep refinement",()=>{const a=go({dt:.01}),b=go({dt:.005});near(a.distance,b.distance,2e-4);near(a.cabinAngle,b.cabinAngle,2e-4)}],
 ["invalid input rejected",()=>{for(const v of [{paddleRadius:.4},{wetBand:0},{paddleArea:-1},{powered:2},{duration:0},{offset:.5}])reject(()=>go(v))}],
 ["deterministic report",()=>ok(JSON.stringify(go({}))===JSON.stringify(go({})))]
 ];
}
for(const [name,fn] of cases({settings,flotation,paddleLoads,dynamics,run:paddleVoyage,hydrostatics}))test(name,fn);
