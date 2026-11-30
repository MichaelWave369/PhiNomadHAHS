import {run} from './src/fault-restraint.mjs';
const shore={"bedHeight":0.25,"slope":-0.25,"z0":1.05,"duration":4},cut=.15025;
const scenarios={free:run({...shore,cutoff:cut,brakeForce:0}),radial:run({...shore,cutoff:cut}),combined:run({...shore,cutoff:cut,brakeTorque:12}),jam:run({...shore,jamTime:cut}),jamFree:run({...shore,jamTime:cut,brakeForce:0}),refined:run({...shore,cutoff:cut,dt:.00025}),stiff:run({...shore,cutoff:cut,brakeSpeed:.03})};
console.log(JSON.stringify({model:'finite dissipative restraint, not rigid lock',acceptance:{maxResidualJ:.5,stiffExpectedRejected:true},scenarios:Object.fromEntries(Object.entries(scenarios).map(([k,r])=>[k,{...r,numericallyAccepted:r.status==='completed_idealized'&&r.peakEnergyResidual<.5}]))},null,2));
