function validateDesign(d){
 const f=Number.isFinite;
 if(!d||!f(d.coreRadius)||d.coreRadius<=0||d.coreRadius>1e6||!Array.isArray(d.layers)||d.layers.length<1||d.layers.length>32)throw new RangeError("invalid design");
 let last=d.coreRadius;
 for(const l of d.layers){
 if(!l||!f(l.radius)||l.radius<=last||l.radius>1e6||!f(l.thickness)||l.thickness<=0||!f(l.maxAmplitude)||l.maxAmplitude<0||l.maxAmplitude>=1||l.radius*(1-l.maxAmplitude)<=l.thickness)throw new RangeError("invalid layer, order or cavity");
 last=l.radius;
 }
}

function classify(gap,tol){return gap>tol?"clear":gap< -tol?"overlap":"contact_or_uncertain";}

function assess(design,states){
 validateDesign(design);
 if(!Array.isArray(states)||states.length!==design.layers.length)throw new RangeError("one state per layer required");
 const tolerance=1e-10*design.layers.at(-1).radius;
 let inner={radius:design.coreRadius,cos:0,sin:0,maxVariation:0};
 const interfaces=[];
 for(let i=0;i<design.layers.length;i++){
 const l=design.layers[i],s=states[i];
 if(!s||!Number.isFinite(s.phase)||!Number.isFinite(s.amplitude)||s.amplitude<0||s.amplitude>l.maxAmplitude)throw new RangeError("state outside articulation limits");
 const angle=6*(s.phase%(Math.PI/3)),v=l.radius*s.amplitude;
 const outer={radius:l.radius,cos:v*Math.cos(angle),sin:v*Math.sin(angle),maxVariation:l.radius*l.maxAmplitude};
 const base=l.radius-l.thickness-inner.radius;
 const radialGap=base-Math.hypot(outer.cos-inner.cos,outer.sin-inner.sin);
 const allStatesGap=base-outer.maxVariation-inner.maxVariation;
 interfaces.push({inner:i===0?"core":i-1,outer:i,radialGap,allStatesGap,status:classify(radialGap,tolerance),allStatesStatus:classify(allStatesGap,tolerance)});
 inner=outer;
 }
 return {interfaces,tolerance,configurationClear:interfaces.every(x=>x.status==="clear"),allStatesClear:interfaces.every(x=>x.allStatesStatus==="clear"),prescribedCoreAngle:0};
}

function sampleMotion(design,start,end,steps=120){
 if(!Number.isInteger(steps)||steps<1||steps>10000)throw new RangeError("invalid steps");
 const initial=assess(design,start);assess(design,end);
 const minima=initial.interfaces.map(x=>x.radialGap);
 let firstNonclear=null;
 // Clamp only the interpolated value to validated endpoint bounds to avoid floating-point overshoot.
 const lerp=(a,b,t)=>t===0?a:t===1?b:Math.max(Math.min(a,b),Math.min(Math.max(a,b),(1-t)*a+t*b));
 for(let j=0;j<=steps;j++){
 const t=j/steps;
 const states=start.map((s,i)=>({phase:lerp(s.phase,end[i].phase,t),amplitude:lerp(s.amplitude,end[i].amplitude,t)}));
 const r=assess(design,states);
 r.interfaces.forEach((x,i)=>minima[i]=Math.min(minima[i],x.radialGap));
 if(!r.configurationClear&&firstNonclear===null)firstNonclear={step:j,fraction:t,interfaces:r.interfaces.filter(x=>x.status!=="clear")};
 }
 return {samples:steps+1,sampledMinRadialGaps:minima,firstNonclear,allStatesClear:initial.allStatesClear,continuousClearanceCertified:initial.allStatesClear};
}

export { assess, sampleMotion };
