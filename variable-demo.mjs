import {run} from './src/variable.mjs';
console.log(JSON.stringify({model:'planar dynamic radial point masses',water:run(),refined:run({dt:.001}),shore:run({bedHeight:.25,slope:-.25,z0:1.05,duration:4}),strokeFailure:run({r0:[.82,.71,.71,.71,.71,.71],rd0:[1,0,0,0,0,0]})},null,2));
