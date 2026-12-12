// World/optics/evaluation only. Never pass pose or target truth to the nerve or fuse().
import { add, sub, mul, length, toHead } from './model.js';

export const STEP = .1;
export const DURATION = 20;
export const ERROR_TOLERANCE = 1;
export const SCENARIOS = {
  hunt: 'Охота · перехват цели',
  fixed: 'Наблюдение с места',
  turn: 'Поворот в неподвижном мире',
  flight: 'Полёт и движущаяся цель',
};
export function poseAt(time, { scenario = 'flight', speed = .18, turn = 24 } = {}) {
  const angle = turn*Math.PI/180;
  if (scenario === 'fixed' || scenario === 'hunt') return { position:[0,0,0], yaw:0, pitch:0, roll:0 };
  if (scenario === 'turn') return { position:[0,0,0], yaw:angle*Math.sin(time*.45),
    pitch:angle*.25*Math.sin(time*.31), roll:angle*.15*Math.sin(time*.62) };
  // First six seconds: forward translation. Then a smooth onset of head rotation.
  const t=Math.max(0,time-6), a=Math.min(1,t/2), envelope=a*a*(3-2*a);
  return { position:[0,.15*Math.sin(time*.3),speed*time],
    yaw:angle*envelope*Math.sin(t*.42), pitch:angle*.2*envelope*Math.sin(t*.31),
    roll:angle*.15*envelope*Math.sin(t*.62) };
}

export function environment() {
  return [
    { kind:'plane', role:'background', point:[0,-2,0], normal:[0,1,0],
      u:[1,0,0], v:[0,0,1], bounds:[-12,12,-6,30], cell:1.2, shades:[2,10] },
    { kind:'plane', role:'background', point:[0,-2,28], normal:[0,0,-1],
      u:[1,0,0], v:[0,1,0], bounds:[-12,12,0,9.6], cell:1.2, shades:[3,11] },
    ...[-1,1].flatMap(side => [4,10,17,23].map((z,i) => ({ kind:'sphere', role:'background',
      center:[side*(3.5+i*.7),-.9,z], radius:.5+i*.14, darkness:13, color:'#425247' }))),
  ];
}

export function worldAt(time, options = {}) {
  const { scenario='flight', depth=10, background=true, target=true, distractor=false, occluder=false, targetMotion='smooth' }=options;
  const moving=scenario!=='turn';
  const point=moving ? [3.2*Math.sin(time*.65),.7+1.1*Math.sin(time*.43),depth+1.4*Math.cos(time*.37)] : [0,.7,depth+1.4];
  if(moving&&targetMotion==='straight')point.splice(0,3,-2+.8*time,.7,depth+1.4);
  if(moving&&targetMotion==='maneuver') {
    point[0]+=.65*Math.sin(2.1*time);point[1]+=.4*Math.sin(1.7*time);point[2]+=.5*Math.sin(1.3*time);
  }
  const objects=background ? environment() : [];
  if (target) objects.push({ kind:'sphere',role:'target',id:'target-1',center:point,radius:.66,darkness:15,color:'#d57843' });
  if (distractor) objects.push({ kind:'sphere',role:'distractor',id:'target-2',
    center:moving ? [3*Math.sin(time*.7+2),1.1*Math.cos(time*.55),depth+2.5] : [3,1,depth+2.5],
    radius:.66,darkness:15,color:'#6596bc' });
  if (occluder) objects.push({ kind:'sphere',role:'occluder',center:[.3,.2,6],radius:1.15,darkness:5,color:'#738779' });
  return { pose:poseAt(time,options), objects, targetWorld:target ? point : null };
}

// Eligibility/identity is evaluation metadata, never input to Hunter.observe().
// Keep the legacy distractor role for saved/control experiments, while the
// UI's "second target" is valid prey in hunt mode.
export function huntTargetId(object) {
  return object.role==='target'?'target-1':object.role==='distractor'?'target-2':null;
}

// Physics/evaluation only: this oracle never enters Hunter.observe().
export function sweptContact(observer0,observer1,target0,target1,radius=1.1) {
  if(!target0||!target1)return null;
  const a=sub(observer0,target0),b=sub(observer1,target1),d=sub(b,a);
  const dd=d.reduce((s,v)=>s+v*v,0);
  const fraction=dd?Math.max(0,Math.min(1,-a.reduce((s,v,i)=>s+v*d[i],0)/dd)):0;
  const distance=length(add(a,mul(d,fraction)));
  if(distance>radius)return null;
  const c=a.reduce((s,v)=>s+v*v,0)-radius*radius;
  const linear=2*a.reduce((s,v,i)=>s+v*d[i],0);
  const entry=c<=0?0:Math.max(0,Math.min(1,(-linear-Math.sqrt(Math.max(0,linear*linear-4*dd*c)))/(2*dd)));
  return {fraction:entry,distance:length(add(a,mul(d,entry))),closestDistance:distance,
    point:add(target0,mul(sub(target1,target0),entry))};
}

export function huntContact(observer0,observer1,world0,world1) {
  const contacts=[];
  world0.objects.forEach((object,i)=>{
    if(object.kind==='plane')return;
    const contact=sweptContact(observer0,observer1,object.center,world1.objects[i].center,.44+object.radius);
    if(contact) {
      const targetId=huntTargetId(object);
      contacts.push({...contact,kind:targetId?'hit':'collision',role:object.role,...(targetId?{targetId}:{})});
    }
  });
  return contacts.sort((a,b)=>a.fraction-b.fraction)[0]??null;
}

// Use the same finite checkerboard geometry for display and ray sampling.
export function planeTiles(plane) {
  const [u0,u1,v0,v1]=plane.bounds, result=[];
  for(let i=0;i<Math.ceil((u1-u0)/plane.cell);i++) for(let j=0;j<Math.ceil((v1-v0)/plane.cell);j++) {
    const u=u0+i*plane.cell, v=v0+j*plane.cell;
    const point=(a,b)=>add(plane.point,add(mul(plane.u,a),mul(plane.v,b)));
    result.push([point(u,v),point(Math.min(u+plane.cell,u1),v),
      point(Math.min(u+plane.cell,u1),Math.min(v+plane.cell,v1)),point(u,Math.min(v+plane.cell,v1))]);
  }
  return result;
}

export function changedFacets(previous, current) {
  return previous ? current.reduce((n,v,i)=>n+Number(v!==previous[i]),0) : 0;
}
export function evaluateHypothesis(estimateHead, targetHead) {
  const error=estimateHead && targetHead ? length(sub(estimateHead,targetHead)) : null;
  return { error, hit:error!==null && error<=ERROR_TOLERANCE,
    falseHypothesis:!!estimateHead && (error===null || error>ERROR_TOLERANCE) };
}

// Score the nearest eligible prey; primary-only control experiments keep
// using evaluateHypothesis(). All association here belongs to the oracle.
export function evaluateHuntHypothesis(estimateHead, world) {
  const targets=world.objects.filter(huntTargetId).map(object=>({object,
    head:toHead(object.center,world.pose)}));
  if(estimateHead)targets.sort((a,b)=>length(sub(estimateHead,a.head))-length(sub(estimateHead,b.head)));
  const target=targets[0];
  return {...evaluateHypothesis(estimateHead,target?.head??null),
    evaluation_target_id:target?huntTargetId(target.object):null,
    evaluation_target_world:target?.object.center??null,evaluation_target_head:target?.head??null};
}

// Explicit serialization boundary: never spread a world/capture object here.
export function ingressPacket({ sequence, time, columns, rows, geometry, samples, enabled }) {
  return { sequence,timestamp_ms:Math.round(time*1000),columns,rows,geometry,
    left:{enabled:enabled[0],samples:samples[0]},right:{enabled:enabled[1],samples:samples[1]} };
}
