function validate(radius, amplitude, phase) {
  if (!Number.isFinite(radius) || radius <= 0 || !Number.isFinite(amplitude) || amplitude < 0 || amplitude >= 1 || !Number.isFinite(phase)) throw new RangeError("invalid geometry");
}

function radialDistance(angle, radius=1, amplitude=0.15, phase=0) {
  validate(radius, amplitude, phase);
  if (!Number.isFinite(angle)) throw new RangeError("invalid angle");
  return radius * (1 + amplitude * Math.cos(6 * ((angle % (2*Math.PI)) - (phase % (2*Math.PI)))));
}

function frame({radius=1, amplitude=0.15, phase=0, coreRadius=0.5, samples=360}={}) {
  validate(radius, amplitude, phase);
  if (!Number.isFinite(coreRadius) || coreRadius <= 0 || !Number.isInteger(samples) || samples < 72 || samples > 7200 || samples % 6 !== 0) throw new RangeError("invalid core or resolution");
  const vertices=Array.from({length:samples},(_,i)=>{
    const a=2*Math.PI*i/samples, r=radialDistance(a,radius,amplitude,phase);
    return [r*Math.cos(a),r*Math.sin(a)];
  });
  const minY=Math.min(...vertices.map(p=>p[1]));
  // Conservative inradius bound for straight edges, not only sampled vertices.
  const clearance=radius*(1-amplitude)*Math.cos(Math.PI/samples)-coreRadius;
  return {vertices, centerHeight:-minY, clearance, coreFits:clearance>0, prescribedCoreAngle:0};
}

function sweep({steps=120,...options}={}) {
  if (!Number.isInteger(steps) || steps<6 || steps>7200) throw new RangeError("invalid sweep resolution");
  const heights=Array.from({length:steps},(_,i)=>frame({...options,phase:Math.PI*i/(3*steps)}).centerHeight);
  return {minHeight:Math.min(...heights),maxHeight:Math.max(...heights),heightRipple:Math.max(...heights)-Math.min(...heights),steps};
}

export { radialDistance, frame, sweep };
