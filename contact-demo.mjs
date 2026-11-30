import {simulate} from './src/contact.mjs';
console.log(JSON.stringify({model:'ideal constrained planar rolling, not full habitat',circle:simulate({amplitude:0}),sixfold:simulate(),frictionFailure:simulate({amplitude:0,friction:0}),contactLoss:simulate({omega:10})},null,2));
