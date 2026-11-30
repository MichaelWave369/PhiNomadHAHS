import {test} from 'node:test';
import {solve} from '../src/variable.mjs';
import {constrain,run} from '../src/constraint-lock.mjs';
function cases({constrain,solve,run}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
 return [
 ["projection preserves unconstrained generalized momentum and energy",()=>{const A=[[4,1],[1,3]],v=[2,-1],c=constrain(A,v,1,solve);near(c.corrected[1],0);near(4*c.corrected[0]+c.corrected[1],7);near(c.reaction,2.75);near(c.removedEnergy,1.375);near(c.corrected[0],1.75)}],
 ["resting engagement has zero impulse",()=>{const c=constrain([[2,0],[0,3]],[2,0],1,solve);near(c.reaction,0);near(c.removedEnergy,0);near(c.corrected[0],2)}],
 ["unlocked control reproduces merged support model",()=>{const r=run({...shore,lockTime:-1});ok(!r.locked&&r.engagement===null);near(r.distance,7.7210453821386675,.00001)}],
 ["engagement accounts for lost kinetic energy",()=>{const r=run(shore);ok(r.status==="completed_idealized"&&r.locked&&r.engagement.energyLoss>0);near(r.engagement.time,.15025);near(r.engagement.postRate,0);near(r.engagement.energyLoss,r.engagement.measuredEnergyLoss,1e-7)}],
 ["sustained constraint holds without active locked motor",()=>{const r=run(shore);near(r.drift,0,1e-9);near(r.radialRates[0],0,1e-9);near(r.disabledMotorWork,0);ok(r.peakReaction>r.engagement.initialReaction&&r.peakEnergyResidual<.1&&r.modes.at(-1).mode==="water")}],
 ["outage isolates cabin from direct rotor braking and stops powered work",()=>{const r=run({...shore,cutoff:.15025});ok(r.status==="completed_idealized"&&r.locked&&r.speed>0);r.postCutoffWork.forEach(x=>near(x,0));near(r.drift,0,1e-9);ok(r.peakEnergyResidual<.1)}],
 ["impulse limit refuses before applying projection",()=>{const r=run({...shore,impulseLimit:0});ok(!r.locked&&r.failure.reason==="impulse_limit"&&r.engagement===null&&Math.abs(r.radialRates[0])>.1);near(r.time,.15025)}],
 ["initial reaction limit refuses engagement",()=>{const r=run({...shore,forceLimit:100});ok(!r.locked&&r.failure.stage==="engagement"&&r.failure.reason==="reaction_limit")}],
 ["sustained overload stops rather than inventing strength",()=>{const r=run({...shore,forceLimit:1000});ok(r.locked&&r.failure.reason==="reaction_limit"&&r.failure.stage!=="engagement"&&r.failure.attemptedReaction!==undefined);ok(r.time<4&&r.time>.15025)}],
 ["time refinement",()=>{const a=run(shore),b=run({...shore,dt:.00025});ok(b.status==="completed_idealized");near(a.distance,b.distance,.01);near(a.peakReaction,b.peakReaction,5);ok(b.peakEnergyResidual<.1);near(b.drift,0,1e-9)}],
 ["lock at initial time and future lock",()=>{const a=run({lockTime:0,duration:.02}),b=run({lockTime:1,duration:.02});ok(a.locked&&!b.locked);near(a.engagement.energyLoss,0);near(a.drift,0,1e-9)}],
 ["invalid settings refused",()=>{for(const p of [{lockSegment:6},{forceLimit:-1},{impulseLimit:-1},{lockTime:-.5}]){let rejected=false;try{run(p)}catch(e){rejected=e instanceof RangeError}ok(rejected)}}]
 ];
}
for(const [name,fn] of cases({constrain,solve,run}))test(name,fn);
