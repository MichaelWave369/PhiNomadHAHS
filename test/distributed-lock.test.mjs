import {test} from 'node:test';
import {solve} from '../src/variable.mjs';
import {project,run} from '../src/distributed-lock.mjs';
function cases({project,solve,run}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
 return [
 ["coupled projection conserves unconstrained momentum",()=>{const A=[[4,1,1],[1,3,.5],[1,.5,2]],v=[2,-1,3],c=project(A,v,[1,2],solve);near(c.corrected[1],0);near(c.corrected[2],0);near(4*c.corrected[0],10);const E=w=>.5*w.reduce((s,x,i)=>s+x*A[i].reduce((t,a,j)=>t+a*w[j],0),0);near(E(v)-E(c.corrected),c.removedEnergy)}],
 ["constraint ordering invariant",()=>{const A=[[4,1,1],[1,3,.5],[1,.5,2]],v=[2,-1,3],a=project(A,v,[1,2],solve),b=project(A,v,[2,1],solve);a.corrected.forEach((x,i)=>near(x,b.corrected[i]));near(a.removedEnergy,b.removedEnergy)}],
 ["single lock reproduces previous milestone",()=>{const r=run({...shore,events:[{time:.15025,lock:[0]}]});ok(r.status==="completed_idealized");near(r.distance,7.405992475689291,.00001);near(r.peakReaction[0],2330.5934863453585,.01)}],
 ["simultaneous engagement energy accounted",()=>{const r=run(shore);ok(r.status==="completed_idealized"&&r.records[0].lock.length===2);near(r.records[0].energyLoss,r.records[0].measuredEnergyLoss,1e-7);ok(r.engagementLoss>=0&&r.peakEnergyResidual<.1)}],
 ["release does not reactivate failed servo or inject impulse",()=>{const r=run(shore);ok(r.locked.join()==="0"&&r.disabled.join()==="0,3");near(r.records[1].energyLoss,0);near(r.records[1].measuredEnergyLoss,0);near(r.disabledMotorWork,0);near(r.peakDrift[3],0,1e-9);ok(Math.abs(r.radii[3]-.74)>1e-5)}],
 ["retained locks have zero sampled drift",()=>{const r=run({...shore,events:[{time:.15025,lock:[0,3]}]});ok(r.status==="completed_idealized");for(const i of [0,3]){near(r.peakDrift[i],0,1e-9);near(r.radialRates[i],0,1e-9)}}],
 ["outage has no active work",()=>{const r=run({...shore,cutoff:.15025});ok(r.status==="completed_idealized");r.postCutoffWork.forEach(x=>near(x,0));near(r.disabledMotorWork,0)}],
 ["insufficient sustained capacity refuses",()=>{const r=run({...shore,forceLimit:1000});ok(r.failure.reason==="reaction_limit"&&r.time<4)}],
 ["loaded release refused atomically",()=>{const r=run({...shore,releaseLimit:0});ok(r.failure.reason==="release_load"&&r.locked.join()==="0,3"&&r.records.length===1);near(r.time,3)}],
 ["sequential engagement preserves first lock",()=>{const r=run({...shore,events:[{time:.15025,lock:[0]},{time:.30025,lock:[3]},{time:3,release:[3]}]});ok(r.status==="completed_idealized"&&r.records.length===3);near(r.peakDrift[0],0,1e-9);near(r.records[1].energyLoss,r.records[1].measuredEnergyLoss,1e-7)}],
 ["refinement",()=>{const a=run(shore),b=run({...shore,dt:.00025});ok(b.status==="completed_idealized");near(a.distance,b.distance,.03);near(a.peakTilt,b.peakTilt,.02);ok(b.peakEnergyResidual<.1)}],
 ["invalid schedules rejected",()=>{for(const events of [[{time:1,release:[0]}],[{time:1,lock:[0,0]}],[{time:1,lock:[0]},{time:1,lock:[1]}],[{time:1,lock:[6]}]]){let bad=false;try{run({events})}catch(e){bad=e instanceof RangeError}ok(bad)}}]
 ];
}
for(const [name,fn] of cases({project,solve,run}))test(name,fn);
