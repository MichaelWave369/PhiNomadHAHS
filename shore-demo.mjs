import {run} from './src/shore.mjs';
console.log(JSON.stringify({model:'coupled planar compliant ramp and water',powered:run(),outageInWater:run({cutoff:3}),outageDuringMixedContact:run({cutoff:1.2}),refined:run({dt:.001})},null,2));
