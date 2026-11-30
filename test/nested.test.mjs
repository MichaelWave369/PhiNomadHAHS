import {test} from 'node:test';
import {assess,sampleMotion} from '../src/nested.mjs';
function fixtures(){
 const good={coreRadius:.35,layers:[{radius:.55,thickness:.04,maxAmplitude:.08},{radius:.8,thickness:.05,maxAmplitude:.1},{radius:1.15,thickness:.06,maxAmplitude:.12}]};
 const tight={coreRadius:.3,layers:[{radius:.65,thickness:.04,maxAmplitude:.2},{radius:.85,thickness:.04,maxAmplitude:.2}]};
 const s=(phase,amplitude)=>({phase,amplitude});
 const start=[s(0,.08),s(0,.1),s(0,.12)],end=[s(Math.PI/3,.08),s(-Math.PI/3,.1),s(2*Math.PI/3,.12)];
 const tightStart=[s(0,.2),s(0,.2)],tightEnd=[s(0,.2),s(Math.PI/3,.2)];
 return {good,tight,s,start,end,tightStart,tightEnd};
}
function cases(api){
 const {assess,sampleMotion}=api,{good,tight,s,start,end,tightStart,tightEnd}=fixtures();
 const check=v=>{if(!v)throw Error("assertion failed")},near=(a,b)=>check(Math.abs(a-b)<1e-9);
 const rejects=fn=>{let ok=false;try{fn()}catch(e){ok=e instanceof RangeError}check(ok)};
 return [
 ["three layers clear at all allowed states",()=>{const r=assess(good,start);check(r.allStatesClear&&r.configurationClear);near(r.interfaces[1].allStatesGap,.076)}],
 ["sixfold periodicity",()=>{const a=assess(good,start),b=assess(good,end);a.interfaces.forEach((x,i)=>near(x.radialGap,b.interfaces[i].radialGap))}],
 ["counterrotation at constant amplitude limits",()=>{const r=sampleMotion(good,start,end,120);check(r.samples===121&&r.firstNonclear===null&&r.continuousClearanceCertified)}],
 ["aligned tight layers clear but opposite lobes overlap",()=>{check(assess(tight,tightStart).configurationClear);const r=assess(tight,[s(0,.2),s(Math.PI/6,.2)]);check(!r.configurationClear&&!r.allStatesClear);near(r.interfaces[1].radialGap,-.14)}],
 ["clear endpoints conceal intermediate overlap",()=>{check(assess(tight,tightEnd).configurationClear);const r=sampleMotion(tight,tightStart,tightEnd);check(r.firstNonclear!==null&&!r.continuousClearanceCertified);near(r.sampledMinRadialGaps[1],-.14)}],
 ["analytic gap agrees with dense angular samples",()=>{const states=[s(.13,.08),s(-.24,.1),s(.07,.12)],r=assess(good,states);for(let i=0;i<good.layers.length;i++){let min=Infinity;for(let j=0;j<36000;j++){const t=2*Math.PI*j/36000,l=good.layers[i],c=l.radius*(1+states[i].amplitude*Math.cos(6*(t-states[i].phase)))-l.thickness,p=i===0?good.coreRadius:good.layers[i-1].radius*(1+states[i-1].amplitude*Math.cos(6*(t-states[i-1].phase)));min=Math.min(min,c-p)}check(min>=r.interfaces[i].radialGap-1e-10&&min-r.interfaces[i].radialGap<1e-6)}}],
 ["touching is not clear",()=>{const r=assess({coreRadius:.5,layers:[{radius:.6,thickness:.1,maxAmplitude:0}]},[s(0,0)]);check(!r.configurationClear&&r.interfaces[0].status==="contact_or_uncertain")}],
 ["invalid inputs rejected",()=>{rejects(()=>assess(good,[s(0,.09),start[1],start[2]]));rejects(()=>assess(good,[s(NaN,0),start[1],start[2]]));rejects(()=>assess(good,start.slice(1)));rejects(()=>assess({...good,layers:[{radius:.6,thickness:.6,maxAmplitude:.1}]},[s(0,0)]));rejects(()=>sampleMotion(good,start,end,0))}],
 ["sample-only path is not continuous certificate",()=>{const r=sampleMotion(tight,[s(0,0),s(0,0)],[s(0,0),s(0,0)],2);check(r.firstNonclear===null&&!r.continuousClearanceCertified)}],
 ["variable amplitude within endpoint limits",()=>{const r=sampleMotion(good,start,[s(0,0),s(1,.03),s(-1,.11)],113);check(r.firstNonclear===null&&r.continuousClearanceCertified)}]
 ];
}
for(const [name,fn] of cases({assess,sampleMotion}))test(name,fn);
