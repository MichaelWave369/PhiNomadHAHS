import {test} from 'node:test';
import {capVolume,hydrostatics,rightingMoment,voyage} from '../src/marine.mjs';
function cases(api){
 const {capVolume,hydrostatics,rightingMoment,voyage}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-8)=>ok(Math.abs(a-b)<t);
 const reject=fn=>{let pass=false;try{fn()}catch(e){pass=e instanceof RangeError}ok(pass)};
 return [
 ["analytic spherical cap endpoints and hemisphere",()=>{near(capVolume(1,0),0);near(capVolume(1,1),2*Math.PI/3);near(capVolume(1,2),4*Math.PI/3)}],
 ["half displacement gives equatorial waterline",()=>{const r=hydrostatics({radius:1,dryMass:1000*2*Math.PI/3});near(r.draft,1);near(r.freeboard,1);near(r.waterplaneArea,Math.PI)}],
 ["Archimedes force balances weight",()=>{const r=hydrostatics();near(r.buoyantForce,r.mass*9.81);near(r.displacedVolume,r.displacementRequired)}],
 ["added retained water reduces freeboard and reserve",()=>{const a=hydrostatics(),b=hydrostatics({ingressMass:100});ok(b.draft>a.draft&&b.freeboard<a.freeboard&&b.reserveMass<a.reserveMass&&b.centerOfMassOffset<a.centerOfMassOffset);near(a.rightingStiffness,b.rightingStiffness)}],
 ["neutral or overweight refuses surface voyage",()=>{const mass=1000*(4*Math.PI*.5**3/3);ok(voyage({dryMass:mass}).status==="not_simulated_no_positive_reserve");ok(voyage({ingressMass:400}).status==="not_simulated_no_positive_reserve")}],
 ["salt water reduces draft at fixed mass",()=>ok(hydrostatics({waterDensity:1025}).draft<hydrostatics().draft)],
 ["righting moment sign and stiffness",()=>{near(rightingMoment(0),0);ok(rightingMoment(.3)<0&&rightingMoment(-.3)>0);near(-rightingMoment(1e-6)/1e-6,hydrostatics().rightingStiffness,1e-6)}],
 ["centered mass has no gravity righting torque",()=>near(rightingMoment(.7,{dryOffset:0}),0)],
 ["unforced conservative coupled energy",()=>{const r=voyage({thrust:0,dragCoefficient:0,rollDamping:0});near(r.energyChange,0,1e-7);near(r.work,0)}],
 ["damped unpowered disturbance loses energy",()=>{const r=voyage({thrust:0});ok(r.dissipation>0&&Math.abs(r.finalTilt)<r.peakTilt);near(r.energyChange,-r.dissipation,1e-7)}],
 ["zero offset quadratic drag analytical equilibrium",()=>{const r=voyage({dryOffset:0,initialTilt:0,initialSpeed:Math.sqrt(20/35)});near(r.speed,Math.sqrt(20/35));near(r.distance,10*Math.sqrt(20/35));near(r.finalTilt,0)}],
 ["powered energy ledger and motion",()=>{const r=voyage();ok(r.status==="completed_idealized"&&r.distance>0&&r.work>0&&r.dissipation>0&&r.peakEnergyResidual<1e-6)}],
 ["timestep refinement",()=>{const a=voyage({dt:.02}),b=voyage({dt:.01});near(a.distance,b.distance,1e-6);near(a.finalTilt,b.finalTilt,1e-6)}],
 ["invalid input rejected",()=>{for(const p of [{radius:0},{ingressMass:-1},{dryOffset:.5},{waterDensity:0},{dt:0},{thrust:Infinity}])reject(()=>voyage(p));reject(()=>capVolume(1,3));reject(()=>rightingMoment(NaN))}],
 ["deterministic output",()=>ok(JSON.stringify(voyage())===JSON.stringify(voyage()))]
 ];
}
for(const [name,fn] of cases({capVolume,hydrostatics,rightingMoment,voyage}))test(name,fn);
