import {run} from './src/constraint-lock.mjs';
const shore={"bedHeight":0.25,"slope":-0.25,"z0":1.05,"duration":4};
console.log(JSON.stringify({model:'ideal inelastic single radial constraint',unlocked:run({...shore,lockTime:-1}),locked:run(shore),outage:run({...shore,cutoff:.15025}),refined:run({...shore,dt:.00025}),impulseRefusal:run({...shore,impulseLimit:0}),engagementRefusal:run({...shore,forceLimit:100}),sustainedOverload:run({...shore,forceLimit:1000})},null,2));
