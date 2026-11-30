import {test} from 'node:test';
import {settings,dynamics} from '../src/variable.mjs';
import {support} from '../src/load-bearing.mjs';
import {brake,restraint,run} from '../src/fault-restraint.mjs';
function cases({brake,restraint,run,settings,dynamics,support}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4},cut=.15025;
 return [
 ["finite brake dissipates and does not hold at zero",()=>{for(const v of [-100,-1,0,1,100]){const f=brake(v,900,.3);ok(Math.abs(f)<=900&&f*v<=0)}near(brake(0,900,.3),0)}],
 ["event gating isolates failed segment and outage",()=>{const p={powered:1,cutoff:2,jamTime:1,jamSegment:2,brakeForce:900,brakeSpeed:.3,brakeTorque:12,brakeRate:.1};near(restraint(p,0).radialBrake(2,1),0);ok(restraint(p,1).disabledSegment===2&&restraint(p,1).radialBrake(2,1)<0);near(restraint(p,1).radialBrake(1,1),0);ok(restraint(p,2).off&&restraint(p,2).rotorBrake(1)<0)}],
 ["unengaged restraints have zero loss",()=>{const r=run({duration:.1});near(r.radialBrakeLoss,0);near(r.rotorBrakeLoss,0);ok(r.jamDrift===null&&r.postCutoffWork===null)}],
 ["non-grid outage stops both active work channels",()=>{const r=run({...shore,cutoff:cut});ok(r.status==="completed_idealized");r.postCutoffWork.forEach(x=>near(x,0));ok(r.radialBrakeLoss>0&&r.peakBrakeForce<=900&&r.peakEnergyResidual<.5)}],
 ["zero brake reproduces prior outage",()=>{const r=run({...shore,cutoff:cut,brakeForce:0});near(r.radialBrakeLoss,0);near(r.distance,7.652303170548863,.0001)}],
 ["single disabled servo has zero work but nonzero drift",()=>{const r=run({...shore,jamTime:cut});ok(r.status==="completed_idealized"&&r.jamDrift>0&&r.radialBrakeLoss>0);near(r.disabledMotorWork,0);ok(r.peakEnergyResidual<.5)}],
 ["rotor brake reaction and relative power",()=>{const p=settings({passiveK:0,passiveD:0,neutral:.75,stopK:0,stopD:0,stopBuffer:.035,offset:0,z0:5,w0:1,powered:0,bearingDamping:0});const y=[0,5,0,0,...p.r0,0,0,1,0,...p.rd0,...Array(9).fill(0)],a=dynamics(y,p,support),b=dynamics(y,p,support,{disabledSegment:-1,radialBrake:()=>0,rotorBrake:()=>-12});near(b.derivative[12]-a.derivative[12],-12/(8+12*.71**2));near(b.derivative[13]-a.derivative[13],1);near(b.derivative[27],12)}],
 ["combined braking energy ledger",()=>{const r=run({...shore,cutoff:cut,brakeTorque:12});ok(r.status==="completed_idealized"&&r.rotorBrakeLoss>0&&r.peakBrakeTorque<=12&&r.peakEnergyResidual<.5)}],
 ["refinement limits distance tilt and energy discrepancy",()=>{const a=run({...shore,cutoff:cut}),b=run({...shore,cutoff:cut,dt:.00025});ok(b.status==="completed_idealized");near(a.distance,b.distance,.03);near(a.peakTilt,b.peakTilt,.03);ok(b.peakEnergyResidual<.5)}],
 ["stiff brake rejected by numerical acceptance threshold",()=>{const r=run({...shore,cutoff:cut,brakeSpeed:.03});ok(r.peakEnergyResidual>.5)}],
 ["stroke limit remains a refusal",()=>{const r=run({r0:[.82,.71,.71,.71,.71,.71],rd0:[1,0,0,0,0,0]});ok(r.failure.reason==="stroke_limit"&&r.time===0)}],
 ["invalid events and brakes rejected",()=>{for(const x of [{jamSegment:6},{jamTime:-.1},{brakeForce:-1},{brakeSpeed:0},{brakeRate:0}]){let failed=false;try{run(x)}catch(e){failed=e instanceof RangeError}ok(failed)}}]
 ];
}
for(const [name,fn] of cases({brake,restraint,run,settings,dynamics,support}))test(name,fn);
