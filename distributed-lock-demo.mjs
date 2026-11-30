import {run} from './src/distributed-lock.mjs';
const shore={"bedHeight":0.25,"slope":-0.25,"z0":1.05,"duration":4};
console.log(JSON.stringify({model:'ideal multiple bilateral radial constraints',nominal:run(shore),refined:run({...shore,dt:.00025}),outage:run({...shore,cutoff:.15025}),hold:run({...shore,events:[{time:.15025,lock:[0,3]}]}),overload:run({...shore,forceLimit:1000}),releaseRefusal:run({...shore,releaseLimit:0})},null,2));
