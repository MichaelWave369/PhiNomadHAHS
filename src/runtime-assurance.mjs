import {run as distributed} from './distributed-lock.mjs';
import {policy} from './supervisor.mjs';

function copy(v){return Array.isArray(v)?v.map(copy):v!==null&&typeof v==="object"?Object.fromEntries(Object.entries(v).map(([k,x])=>[k,copy(x)])):v;}

function createGuard(policy,options={}){
 const {maxAge=.03,watchdog=.03,maxGap=.011,tiltDisagreement=.03,dwell=.5,config={}}=options;
 if(![maxAge,watchdog,maxGap,tiltDisagreement,dwell].every(x=>Number.isFinite(x)&&x>=0)||watchdog===0||maxGap===0)throw new RangeError("invalid guard settings");
 const cfg={releaseLoad:250,releaseTilt:.2,releaseSpeed:3,...config,releaseDwell:0};policy(null,cfg);
 let lastNow=-1,lastSeq=-1,lastStamp=-1,lastGood=null,started=null,trip=null,disabled=[],since={},previousEligible=[],ledger=[];
 const empty=(reason,trip=false)=>({trip,reason,disable:[...disabled],lock:[],release:[]});
 function tick(now,packet){
 if(!Number.isFinite(now)||now<0||now<=lastNow)throw new RangeError("nonmonotonic receiver clock");
 lastNow=now;started??=now;
 function finish(action){ledger.push({now,packet:copy(packet??null),action:copy(action)});return action}
 function stop(reason){trip??={time:now,reason};since={};previousEligible=[];return finish(empty(trip.reason,true))}
 if(trip)return stop(trip.reason);
 if(packet==null){since={};previousEligible=[];return now-(lastGood??started)>=watchdog-1e-12?stop("watchdog_timeout"):finish(empty("missing_packet"))}
 const {seq,stamp,tiltB,state}=packet;
 if(!Number.isSafeInteger(seq)||seq<0||!Number.isFinite(stamp)||stamp<0||!state||state.time!==stamp||!Number.isFinite(tiltB)||!Number.isFinite(state.tilt))return stop("malformed_packet");
 if(stamp>now+1e-12)return stop("future_packet");
 if(now-stamp>maxAge+1e-12)return stop("stale_packet");
 if(seq<=lastSeq||stamp<=lastStamp)return stop("replayed_packet");
 if(lastGood!==null&&now-lastGood>=watchdog-1e-12)return stop("watchdog_timeout");
 if(Math.abs(state.tilt-tiltB)>tiltDisagreement)return stop("sensor_disagreement");
 const s={...state,tilt:Math.abs(tiltB)>Math.abs(state.tilt)?tiltB:state.tilt},base=policy(s,cfg);
 if(base.reason==="invalid_telemetry")return stop("invalid_telemetry");
 disabled=[...new Set([...disabled,...base.disable])].sort((a,b)=>a-b);
 if(base.trip)return stop(base.reason);
 const continuous=lastGood!==null&&seq===lastSeq+1&&stamp-lastStamp<=maxGap+1e-12&&now-lastGood<=maxGap+1e-12;
 if(!continuous)since={};
 const eligible=s.mode==="water"&&Math.abs(s.tilt)<=cfg.releaseTilt&&Math.abs(s.speed)<=cfg.releaseSpeed?s.locked.filter(i=>Math.abs(s.reactions[i])<=cfg.releaseLoad):[];
 for(const i of Object.keys(since))if(!eligible.includes(Number(i)))delete since[i];
 for(const i of eligible)if(!continuous||!previousEligible.includes(i)||since[i]===undefined)since[i]=stamp;
 previousEligible=eligible;lastSeq=seq;lastStamp=stamp;lastGood=now;
 const release=base.lock.length?[]:eligible.filter(i=>stamp-since[i]>=dwell-1e-12&&s.lockAges[i]>=dwell-1e-12).sort((a,b)=>a-b).slice(0,1);
 return finish({...base,disable:[...disabled],release,reason:base.lock.length?base.reason:release.length?"qualified_release":eligible.length?"await_dwell":base.reason==="low_load_release"?"monitor":base.reason});
 }
 return {tick,ledger};
}

function replay(entries,policy,options={}){const g=createGuard(policy,options);return entries.map(e=>g.tick(e.now,e.packet));}

function authorize(action,s){
 const validIds=a=>Array.isArray(a)&&new Set(a).size===a.length&&a.every(i=>Number.isInteger(i)&&i>=0&&i<6);
 const valid=action&&typeof action.trip==="boolean"&&validIds(action.disable)&&validIds(action.lock)&&validIds(action.release)&&action.lock.every(i=>action.disable.includes(i)&&!s.locked.includes(i)&&!s.released.includes(i))&&action.release.every(i=>s.locked.includes(i)&&s.disabled.includes(i))&&!action.lock.some(i=>action.release.includes(i))&&(!action.trip||!action.lock.length&&!action.release.length);
 return valid?action:{trip:true,reason:"command_interlock",disable:[...s.disabled],lock:[],release:[]};
}

function runAssured(input={},distributed,policy){
 const {period=.01,faults=[{time:.15,segment:0},{time:.15,segment:3}],injections=[],options={},...params}=input;
 if(!Array.isArray(faults)||faults.some(f=>!f||!Number.isFinite(f.time)||f.time<0||!Number.isInteger(f.segment)||f.segment<0||f.segment>=6)||!Array.isArray(injections)||injections.some(f=>!f||!Number.isFinite(f.start)||!Number.isFinite(f.end)||f.start<0||f.end<=f.start||!["missing","stale","replay","disagree"].includes(f.kind)))throw new RangeError("invalid injection");
 const g=createGuard(policy,options);let seq=0,previous=null,commands=[];
 const result=distributed({...params,supervision:{period,decide:s=>{
 let packet={seq:seq++,stamp:s.time,tiltB:s.tilt,state:{...s,faults:[...new Set(faults.filter(f=>f.time<=s.time).map(f=>f.segment))]}};
 const f=injections.find(f=>s.time>=f.start&&s.time<f.end);
 if(f?.kind==="missing")packet=null;
 if(f?.kind==="stale"&&packet){packet.stamp-=.05;packet.state.time=packet.stamp;}
 if(f?.kind==="replay")packet=previous;
 if(f?.kind==="disagree"&&packet)packet.tiltB+=.1;
 if(packet)previous=copy(packet);
 const a=authorize(g.tick(s.time,packet),s);commands.push(a);return a;
 }}});
 const reproduced=replay(g.ledger,policy,options);
 return {...result,telemetry:g.ledger,commands,replayMatches:JSON.stringify(reproduced)===JSON.stringify(g.ledger.map(e=>e.action))};
}

export {createGuard,replay,authorize};
export function run(input={}){return runAssured(input,distributed,policy);}
