import {run as baseline} from './src/variable.mjs';
import {run} from './src/load-bearing.mjs';
const shore={"bedHeight":0.25,"slope":-0.25,"z0":1.05,"duration":4};
console.log(JSON.stringify({model:'passive radial support and compliant pre-limit bumpers',baseline:baseline(shore),powered:run(shore),refined:run({...shore,dt:.00025}),coarse:run({...shore,dt:.002}),cutoff:run({...shore,cutoff:.15025}),unpowered:run({...shore,powered:0})},null,2));
