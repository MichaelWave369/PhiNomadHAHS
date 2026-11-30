import {test} from 'node:test';
import {defaultDesign,sweep,initial,targets,tick,experiment} from '../src/articulation.mjs';
function cases(api){
 const {defaultDesign,sweep,initial,targets,tick,experiment}=api,ok=x=>{if(!x)throw Error("assertion failed")},near=(a,b,t=1e-9)=>ok(Math.abs(a-b)<t),reject=fn=>{let pass=false;try{fn()}catch(e){pass=e instanceof RangeError}ok(pass)};
 const tight=()=>({coreRadius:.08,outerRadius:1.4,margin:0,segments:Array.from({length:6},(_,i)=>({min:.5,max:.9,footprint:i<2?.36:.02,rate:4,resistance:1}))});
 return [
 ["six independently bounded targets",()=>{const d=defaultDesign(),t=targets(d,"land",[0,.2,.4,.6,.8,1]);near(t[0],.60);near(t[5],.82);ok(t.every((x,i)=>i===0||x>t[i-1]))}],
 ["mode policy is bounded and park retracts",()=>{const d=defaultDesign(),a=Array(6).fill(1);near(targets(d,"water",a)[0],.765);near(targets(d,"mixed",a)[0],.71);near(targets(d,"park",a)[0],.60)}],
 ["default motion retains positive clearance and reaches demands",()=>{const a=experiment();ok(a.reached&&!a.firstLatch&&a.final.minGap>0);near(a.final.work,20*a.goal.reduce((s,x)=>s+x-.6,0))}],
 ["rate limiting",()=>{const d=defaultDesign(),s=initial(d,Array(6).fill(.6)),n=tick(d,s,Array(6).fill(.82),{dt:.1});n.radial.forEach(r=>near(r,.606));near(n.work,.72)}],
 ["jam latches on third missed command and stops all travel",()=>{const r=experiment({jammed:[2]});ok(r.firstLatch.step===3&&r.firstLatch.segment===2&&!r.reached);near(r.final.radial[2],.6);near(r.final.radial[0],.618);near(r.final.work,1.8)}],
 ["power cut latches and freezes modeled positions",()=>{const a=experiment({cutoffStep:5}),b=experiment({steps:5});ok(a.firstLatch.reason==="power_cut"&&a.firstLatch.step===6);near(a.final.work,b.final.work);a.final.radial.forEach((v,i)=>near(v,b.final.radial[i]))}],
 ["clear endpoints can have colliding swept disks",()=>{const d=tight(),a=[.5,.9,.9,.9,.9,.9],b=[.9,.5,.9,.9,.9,.9];ok(sweep(d,a,a).clear&&sweep(d,b,b).clear);const r=sweep(d,a,b);ok(!r.clear&&r.worst.kind==="pair");near(r.minGap,-.02);near(r.worst.fraction,.5)}],
 ["unsafe command holds atomically",()=>{const d=tight(),a=[.5,.9,.9,.9,.9,.9],b=[.9,.5,.9,.9,.9,.9],s=initial(d,a),r=tick(d,s,b,{dt:.1});ok(r.latched.reason==="command_clearance");near(r.work,0);ok(JSON.stringify(r.radial)===JSON.stringify(a))}],
 ["jammed path independently checked",()=>{const d=tight(),a=[.5,.9,.9,.9,.9,.9],b=[.9,.7,.9,.9,.9,.9];ok(sweep(d,a,b).clear);const r=tick(d,initial(d,a),b,{dt:.1,jammed:[0]});ok(r.latched.reason==="observed_clearance");near(r.work,0)}],
 ["inner and outer boundaries reject touch",()=>{const d=defaultDesign();d.margin=.045;ok(!sweep(d,Array(6).fill(.6),Array(6).fill(.6)).clear);const e=defaultDesign();e.outerRadius=.905;ok(!sweep(e,Array(6).fill(.82),Array(6).fill(.82)).clear)}],
 ["invalid demand and initial overlap rejected",()=>{const d=defaultDesign();reject(()=>targets(d,"land",[1,1,1,1,1,2]));reject(()=>targets(d,"unknown",Array(6).fill(0)));reject(()=>initial(d,Array(6).fill(.59)));reject(()=>tick(d,initial(d,Array(6).fill(.6)),Array(6).fill(.7),{dt:0}))}],
 ["deterministic results",()=>ok(JSON.stringify(experiment())===JSON.stringify(experiment()))]
 ];
}
for(const [name,fn] of cases({defaultDesign,sweep,initial,targets,tick,experiment}))test(name,fn);
