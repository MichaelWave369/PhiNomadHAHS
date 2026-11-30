import {run} from './src/stabilization.mjs';
console.log(JSON.stringify({model:'planar coupled shell and eccentric cabin',passive:run(),feedback:run({kp:12,kd:5}),unpowered:run({powered:0,b0:.2,w0:.4}),frictionFailure:run({amplitude:0,offset:0,friction:0}),contactFailure:run({w0:20})},null,2));
