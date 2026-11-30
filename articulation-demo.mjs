import {experiment} from './src/articulation.mjs';
console.log(JSON.stringify({model:'six radial disk footprint kinematic surrogate',land:experiment(),water:experiment({mode:'water'}),mixed:experiment({mode:'mixed'}),jam:experiment({jammed:[2]}),outage:experiment({cutoffStep:5})},null,2));
