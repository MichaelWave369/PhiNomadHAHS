import {run} from './src/supervisor.mjs';
const shore={bedHeight:.25,slope:-.25,z0:1.05,duration:4};
console.log(JSON.stringify({model:'sampled deterministic supervisory policy',nominal:run(shore),refined:run({...shore,dt:.00025}),outage:run({...shore,cutoff:.15025}),tiltTrip:run({...shore,config:{tiltLimit:.1}}),rateGate:run({...shore,config:{lockRate:.05}}),noFault:run({...shore,faults:[]})},null,2));
