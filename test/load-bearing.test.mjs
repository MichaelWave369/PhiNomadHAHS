import {test} from 'node:test';
import {settings,run as baseline} from '../src/variable.mjs';
import {support,run} from '../src/load-bearing.mjs';
function tests({support,run,baseline,settings}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t);
 const shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
 const p=settings({passiveK:18000,passiveD:100,neutral:.75,stopK:100000,stopD:400,stopBuffer:.035});
 return [
 ["passive potential derivative and dissipative power",()=>{for(const r of [.61,.7,.81])for(const v of [-.8,0,.8]){const a=support(r,v,p),grad=(support(r+1e-7,0,p).potential-support(r-1e-7,0,p).potential)/2e-7;near(a.force*v+grad*v,-a.loss,.00001);ok(a.loss>=0)}}],
 ["compression-only stop damping and restoring force",()=>{ok(support(.61,-1,p).stopForce>support(.61,1,p).stopForce);ok(support(.81,1,p).stopForce>support(.81,-1,p).stopForce);near(support(.7,0,p).stopForce,0)}],
 ["original shore failure retained",()=>{const r=baseline(shore);ok(r.failure.reason==="stroke_limit");near(r.time,.172)}],
 ["zero support reproduces original failure",()=>{const r=run({...shore,dt:.002,passiveK:0,passiveD:0,stopK:0,stopD:0});ok(r.failure.reason==="stroke_limit");near(r.time,.172)}],
 ["supported shore completes sampled stroke and water transition",()=>{const r=run(shore);ok(r.status==="completed_idealized"&&r.minRadius>.6&&r.maxRadius<.82&&r.peakStopForce>0&&r.modes.some(x=>x.mode==="mixed")&&r.modes.at(-1).mode==="water");ok(r.supportLoss>0)}],
 ["refinement limits distance and energy discrepancy",()=>{const a=run(shore),b=run({...shore,dt:.00025});ok(b.status==="completed_idealized");near(a.distance,b.distance,.03);near(a.peakTilt,b.peakTilt,.02);ok(a.peakEnergyResidual<.5&&b.peakEnergyResidual<.5)}],
 ["non-grid outage disables both active work channels",()=>{const r=run({...shore,cutoff:.15025});ok(r.status==="completed_idealized"&&r.cutoffWork!==null);r.postCutoffWork.forEach(x=>near(x,0));ok(r.supportLoss>0)}],
 ["unpowered passive support can still move",()=>{const r=run({...shore,powered:0});ok(r.status==="completed_idealized"&&r.supportLoss>0&&r.distance>0);near(r.rotorWork,0);near(r.radialWork,0)}],
 ["water support energy accounting",()=>{const r=run({duration:.5});ok(r.status==="completed_idealized"&&r.peakEnergyResidual<.1&&r.supportLoss>=0)}],
 ["stroke limit remains a refusal",()=>{const r=run({r0:[.82,.71,.71,.71,.71,.71],rd0:[1,0,0,0,0,0]});ok(r.failure.reason==="stroke_limit"&&r.time===0)}],
 ["invalid support settings rejected",()=>{for(const x of [{passiveK:-1},{stopBuffer:.12},{neutral:.9},{cutoff:-.2}]){let failed=false;try{run(x)}catch(e){failed=e instanceof RangeError}ok(failed)}}],
 ["overweight refuses",()=>ok(run({cabinMass:600}).status==="refused_no_positive_reserve")]
 ];
}
for(const [name,fn] of tests({support,run,baseline,settings}))test(name,fn);
