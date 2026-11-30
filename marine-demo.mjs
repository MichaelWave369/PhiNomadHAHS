import {voyage} from './src/marine.mjs';
console.log(JSON.stringify({model:'sealed sphere static flotation and fixed-heave surge/roll surrogate',dry:voyage(),retainedWater:voyage({ingressMass:100}),overload:voyage({ingressMass:400}),unpowered:voyage({thrust:0})},null,2));
