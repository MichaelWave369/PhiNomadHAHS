import {paddleVoyage} from './src/paddles.mjs';
console.log(JSON.stringify({model:'fixed-heave six-paddle coupled surrogate',feedback:paddleVoyage(),driveOnly:paddleVoyage({kp:0,kd:0}),noBlades:paddleVoyage({paddleArea:0}),retainedWater:paddleVoyage({ingressMass:100}),overload:paddleVoyage({ingressMass:400})},null,2));
