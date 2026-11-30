import {run} from './src/runtime-assurance.mjs';
const shore={"bedHeight":0.25,"slope":-0.25,"z0":1.05,"duration":4};
for(const [name,input] of Object.entries({nominal:shore,refined:{...shore,dt:.00025},missing:{...shore,injections:[{kind:'missing',start:.5,end:.6}]},disagree:{...shore,injections:[{kind:'disagree',start:.5,end:.6}]},replay:{...shore,injections:[{kind:'replay',start:.5,end:.6}]},stale:{...shore,injections:[{kind:'stale',start:.5,end:.6}]}})){const {telemetry,commands,...summary}=run(input);console.log(JSON.stringify({name,...summary,samples:telemetry.length},null,2));}
