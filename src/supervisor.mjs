import {run as distributed} from './distributed-lock.mjs';

function policy(s,config={}){
 const p={tiltLimit:.45,loadLimit:2800,lockRate:1,releaseLoad:250,releaseTilt:.2,releaseSpeed:3,releaseDwell:.5,...config};
 if(Object.values(p).some(v=>!Number.isFinite(v)||v<0))throw new RangeError("invalid policy");
 const validIds=a=>Array.isArray(a)&&new Set(a).size===a.length&&a.every(i=>Number.isInteger(i)&&i>=0&&i<6);
 const valid=s&&Number.isFinite(s.time)&&s.time>=0&&Number.isFinite(s.tilt)&&Number.isFinite(s.speed)&&["land","mixed","water","air"].includes(s.mode)&&typeof s.power==="boolean"&&validIds(s.faults)&&validIds(s.disabled)&&validIds(s.locked)&&validIds(s.released)&&s.locked.every(i=>s.disabled.includes(i))&&s.released.every(i=>s.disabled.includes(i)&&!s.locked.includes(i))&&Array.isArray(s.rates)&&s.rates.length===6&&s.rates.every(Number.isFinite)&&s.locked.every(i=>Number.isFinite(s.reactions?.[i])&&Number.isFinite(s.lockAges?.[i])&&s.lockAges[i]>=0);
 if(!valid)return {trip:true,reason:"invalid_telemetry",disable:[],lock:[],release:[]};
 const disable=[...new Set([...s.disabled,...s.faults])].sort((a,b)=>a-b);
 const trip=!s.power||Math.abs(s.tilt)>=p.tiltLimit||s.locked.some(i=>Math.abs(s.reactions[i])>=p.loadLimit);
 if(trip)return {trip:true,reason:!s.power?"power_unavailable":Math.abs(s.tilt)>=p.tiltLimit?"tilt_limit":"load_limit",disable,lock:[],release:[]};
 const lock=s.faults.filter(i=>!s.locked.includes(i)&&!s.released.includes(i)&&Math.abs(s.rates[i])<=p.lockRate).sort((a,b)=>a-b);
 const release=s.mode==="water"&&Math.abs(s.tilt)<=p.releaseTilt&&Math.abs(s.speed)<=p.releaseSpeed?s.locked.filter(i=>Math.abs(s.reactions[i])<=p.releaseLoad&&s.lockAges[i]>=p.releaseDwell).sort((a,b)=>a-b):[];
 return {trip:false,reason:lock.length?"fault_lock":release.length?"low_load_release":s.faults.some(i=>!s.locked.includes(i)&&!s.released.includes(i))?"await_rate":"monitor",disable,lock,release:lock.length?[]:release.slice(0,1)};
}

function supervised(input={},run,policy){
 const {faults=[{time:.15,segment:0},{time:.15,segment:3}],period=.01,config={},...params}=input;
 if(!Array.isArray(faults)||faults.some(f=>!f||!Number.isFinite(f.time)||f.time<0||!Number.isInteger(f.segment)||f.segment<0||f.segment>=6))throw new RangeError("invalid injected faults");
 return run({...params,supervision:{period,decide:s=>policy({...s,faults:[...new Set(faults.filter(f=>f.time<=s.time).map(f=>f.segment))]},config)}});
}

export {policy};
export function run(input={}){return supervised(input,distributed,policy);}
