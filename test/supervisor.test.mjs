import {test} from 'node:test';
import {run as scheduled} from '../src/distributed-lock.mjs';
import {policy,run} from '../src/supervisor.mjs';
function cases({policy,run,scheduled}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
 const telemetry={time:1,mode:"water",tilt:.1,speed:1,power:true,disabled:[0],locked:[0],released:[],faults:[0],rates:Array(6).fill(0),reactions:{0:100},lockAges:{0:1}};
 return [
 ["malformed telemetry trips",()=>{for(const s of [null,{...telemetry,tilt:NaN},{...telemetry,reactions:{}},{...telemetry,released:[0]}])ok(policy(s).reason==="invalid_telemetry")}],
 ["release needs water low load tilt speed and dwell",()=>{ok(policy(telemetry).release[0]===0);for(const s of [{mode:"mixed"},{reactions:{0:251}},{tilt:.21},{speed:3.1},{lockAges:{0:.49}}])ok(policy({...telemetry,...s}).release.length===0)}],
 ["trip takes priority over release",()=>{ok(policy({...telemetry,power:false}).reason==="power_unavailable");ok(policy({...telemetry,tilt:.5}).reason==="tilt_limit");ok(policy({...telemetry,reactions:{0:3000}}).reason==="load_limit")}],
 ["fault disabled immediately even when lock rate too high",()=>{const s={...telemetry,faults:[0,3],rates:[0,0,0,2,0,0]};const a=policy(s);ok(a.disable.includes(3)&&!a.lock.includes(3));ok(policy({...s,rates:Array(6).fill(0)}).lock.includes(3))}],
 ["released failed actuator never automatically relocks",()=>{const a=policy({...telemetry,locked:[],released:[0]});ok(a.disable.includes(0)&&a.lock.length===0)}],
 ["closed loop chooses release from state and accounts energy",()=>{const r=run(shore);ok(r.status==="completed_idealized"&&r.records.length===2&&r.trip===null);near(r.records[0].time,.15);near(r.records[1].time,1.63);ok(Math.abs(r.records[1].releaseReactions[3])<=250&&r.disabled.join()==="0,3"&&r.locked.join()==="0");near(r.disabledMotorWork,0);ok(r.peakEnergyResidual<.1)}],
 ["no fault reproduces nominal model",()=>{const r=run({...shore,faults:[]});ok(r.records.length===0&&r.trip===null);near(r.distance,7.7210453821386675,.00001)}],
 ["scheduled distributed regression unchanged",()=>{const r=scheduled(shore);near(r.distance,7.206020581850798,.00001);near(r.records[1].time,3)}],
 ["power trip latched and no new releases",()=>{const r=run({...shore,cutoff:.15025});ok(r.trip.reason==="power_unavailable"&&r.locked.length===2&&r.records.length===1);r.postTripWork.forEach(x=>near(x,0));r.postCutoffWork.forEach(x=>near(x,0))}],
 ["tilt trip stops work but is not a physical tilt bound",()=>{const r=run({...shore,config:{tiltLimit:.1}});ok(r.trip.reason==="tilt_limit"&&r.peakTilt>.1);r.postTripWork.forEach(x=>near(x,0))}],
 ["rate-gated later lock and overload trip",()=>{const r=run({...shore,config:{lockRate:.05}});ok(r.records[0].lock.join()==="3"&&r.records[1].lock.join()==="0"&&r.records[1].time>r.records[0].time&&r.trip.reason==="load_limit");r.postTripWork.forEach(x=>near(x,0));ok(r.peakEnergyResidual<.1)}],
 ["refinement preserves decisions and motion",()=>{const a=run(shore),b=run({...shore,dt:.00025});ok(b.status==="completed_idealized");near(a.records[1].time,b.records[1].time);near(a.distance,b.distance,.01);ok(b.peakEnergyResidual<.1)}],
 ["invalid configuration refused",()=>{for(const p of [{period:0},{faults:[{time:0,segment:6}]},{config:{lockRate:-1}}]){let bad=false;try{run(p)}catch(e){bad=e instanceof RangeError}ok(bad)}}]
 ];
}
for(const [name,fn] of cases({policy,run,scheduled}))test(name,fn);
