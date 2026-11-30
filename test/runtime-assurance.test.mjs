import {test} from 'node:test';
import {policy} from '../src/supervisor.mjs';
import {createGuard,replay,authorize,run} from '../src/runtime-assurance.mjs';
function cases({createGuard,replay,authorize,run,policy}){
 const ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t),shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
 const packet=(t,seq,over={})=>({seq,stamp:t,tiltB:.1,state:{time:t,mode:"water",tilt:.1,speed:1,power:true,disabled:[0],locked:[0],released:[],faults:[0],rates:Array(6).fill(0),reactions:{0:100},lockAges:{0:1},...over}});
 return [
 ["fresh packet and consecutive sampled dwell",()=>{const g=createGuard(policy,{dwell:.02});ok(g.tick(0,packet(0,0)).release.length===0);ok(g.tick(.01,packet(.01,1)).release.length===0);ok(g.tick(.02,packet(.02,2)).release[0]===0)}],
 ["ineligible sample resets dwell",()=>{const g=createGuard(policy,{dwell:.02});g.tick(0,packet(0,0));g.tick(.01,packet(.01,1,{mode:"mixed"}));g.tick(.02,packet(.02,2));ok(g.tick(.03,packet(.03,3)).release.length===0);ok(g.tick(.04,packet(.04,4)).release[0]===0)}],
 ["missing packet inhibits actions and resets dwell",()=>{const g=createGuard(policy,{dwell:.02});g.tick(0,packet(0,0));ok(g.tick(.01,null).reason==="missing_packet");g.tick(.02,packet(.02,2));ok(g.tick(.03,packet(.03,3)).release.length===0)}],
 ["watchdog latches",()=>{const g=createGuard(policy);g.tick(0,packet(0,0));g.tick(.01,null);ok(g.tick(.03,null).reason==="watchdog_timeout");ok(g.tick(.04,packet(.04,4)).trip)}],
 ["sequence replay rejected",()=>{const g=createGuard(policy);g.tick(0,packet(0,0));ok(g.tick(.01,packet(0,0)).reason==="replayed_packet")}],
 ["stale and future stamps refused",()=>{ok(createGuard(policy).tick(.1,packet(.01,1)).reason==="stale_packet");ok(createGuard(policy).tick(0,packet(.01,1)).reason==="future_packet")}],
 ["disagreement and malformed telemetry trip",()=>{ok(createGuard(policy).tick(0,{...packet(0,0),tiltB:.3}).reason==="sensor_disagreement");ok(createGuard(policy).tick(0,{}).reason==="malformed_packet")}],
 ["sequence gap resets dwell",()=>{const g=createGuard(policy,{dwell:.02});g.tick(0,packet(0,0));g.tick(.01,packet(.01,2));ok(g.tick(.02,packet(.02,3)).release.length===0)}],
 ["independent command interlock rejects relock and unlock",()=>{const s={locked:[0],disabled:[0,3],released:[3]},a={trip:false,disable:[0,3],lock:[3],release:[]};ok(authorize(a,s).reason==="command_interlock");ok(authorize({...a,lock:[],release:[2]},s).trip)}],
 ["ledger replays identical actions",()=>{const g=createGuard(policy);g.tick(0,packet(0,0));g.tick(.01,null);g.tick(.04,null);ok(JSON.stringify(replay(g.ledger,policy))===JSON.stringify(g.ledger.map(e=>e.action)))}],
 ["closed-loop assurance retains fault isolation",()=>{const r=run(shore);ok(r.status==="completed_idealized"&&r.replayMatches&&r.records.length>=1);near(r.disabledMotorWork,0);ok(r.peakEnergyResidual<.1)}],
 ["missing-data integration trip stops active work",()=>{const r=run({...shore,injections:[{kind:"missing",start:.5,end:.6}]});ok(r.trip.reason==="watchdog_timeout"&&r.replayMatches);r.postTripWork.forEach(x=>near(x,0))}],
 ["disagreement integration trip stops active work",()=>{const r=run({...shore,injections:[{kind:"disagree",start:.5,end:.6}]});ok(r.trip.reason==="sensor_disagreement"&&r.replayMatches);r.postTripWork.forEach(x=>near(x,0))}],
 ["receiver clock monotonic",()=>{const g=createGuard(policy);g.tick(0,packet(0,0));let rejected=false;try{g.tick(0,null)}catch(e){rejected=e instanceof RangeError}ok(rejected)}]
 ];
}
for(const [name,fn] of cases({createGuard,replay,authorize,run,policy}))test(name,fn);
