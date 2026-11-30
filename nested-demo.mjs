import {assess,sampleMotion} from './src/nested.mjs';
function fixtures(){
 const good={coreRadius:.35,layers:[{radius:.55,thickness:.04,maxAmplitude:.08},{radius:.8,thickness:.05,maxAmplitude:.1},{radius:1.15,thickness:.06,maxAmplitude:.12}]};
 const tight={coreRadius:.3,layers:[{radius:.65,thickness:.04,maxAmplitude:.2},{radius:.85,thickness:.04,maxAmplitude:.2}]};
 const s=(phase,amplitude)=>({phase,amplitude});
 const start=[s(0,.08),s(0,.1),s(0,.12)],end=[s(Math.PI/3,.08),s(-Math.PI/3,.1),s(2*Math.PI/3,.12)];
 const tightStart=[s(0,.2),s(0,.2)],tightEnd=[s(0,.2),s(Math.PI/3,.2)];
 return {good,tight,s,start,end,tightStart,tightEnd};
}
const {good,tight,start,end,tightStart,tightEnd}=fixtures();
console.log(JSON.stringify({model:'2D concentric continuous radial envelopes, not dynamics',good,start,end,initial:assess(good,start),motion:sampleMotion(good,start,end),tight,tightStart,tightEnd,collision:sampleMotion(tight,tightStart,tightEnd)},null,2));
