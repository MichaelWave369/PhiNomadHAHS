import {test} from 'node:test';
import assert from 'node:assert/strict';
import {radialDistance,frame,sweep} from '../src/geometry.mjs';
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-10);
test('sixfold symmetry and phase periodicity',()=>{
 for(let i=0;i<60;i++){const a=i/10;close(radialDistance(a),radialDistance(a+Math.PI/3));close(radialDistance(a,1,.15,.2),radialDistance(a,1,.15,.2+Math.PI/3));}
});
test('phase shifts envelope',()=>close(radialDistance(.7,1,.2,.3),radialDistance(.4,1,.2,0)));
test('circle has constant radius and no phase ripple',()=>{close(radialDistance(.4,2,0),2);close(sweep({amplitude:0}).heightRipple,0);});
test('clearance rejects overlap and accounts for polygon edges',()=>{assert.ok(frame().coreFits);assert.ok(!frame({coreRadius:.9}).coreFits);assert.ok(frame().clearance<.35);assert.ok(!frame({radius:1,amplitude:0,coreRadius:1}).coreFits);});
test('sampled flat-ground contact and prescribed core angle',()=>{for(const phase of [0,.123,.5]){const f=frame({phase});close(Math.min(...f.vertices.map(v=>v[1]+f.centerHeight)),0);assert.equal(f.prescribedCoreAngle,0);}});
test('lobed envelope has support-height ripple',()=>{const s=sweep();assert.ok(s.heightRipple>0);assert.ok(s.maxHeight<=1.15+1e-10);assert.ok(s.minHeight>=.85-1e-10);});
test('invalid parameters fail closed',()=>{for(const options of [{radius:0},{amplitude:1},{amplitude:-.1},{phase:NaN},{coreRadius:0},{samples:73},{samples:7206}])assert.throws(()=>frame(options),RangeError);assert.throws(()=>radialDistance(Infinity),RangeError);assert.throws(()=>sweep({steps:0}),RangeError);});
