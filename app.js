import { API_BASE } from './config.js';
import { add, sub, mul, dot, cross, unit, length, makeEye, sampleEye, candidates, fuse,
  poseEye, toWorld, toHead, rotate, surfaceDarkness } from './model.js';
import { STEP, DURATION, ERROR_TOLERANCE, SCENARIOS, worldAt, planeTiles,
  changedFacets, evaluateHypothesis, evaluateHuntHypothesis, huntTargetId, ingressPacket, huntContact } from './world.js';
import {Hunter} from './hunter.js';

const $ = id => document.getElementById(id);
const scene = $('scene'), ctx = scene.getContext('2d');
const colors = ['#66dfc5', '#ffbc78'];
let eyes, revision = 0, sequence = 0, time = 0, paused = false, finished = false, latest = null, estimate = null;
let records = [], hits = 0, hypotheses = 0, outside = 0, previewWorld;
let hunter=null,outcome=null,pendingContact=null;
let frameHunt=true;
const tileCache = new WeakMap();
let cameraView=null,cameraStamp=performance.now();
let azimuth = -1.0, elevation = .46, distance = 22, drag = null, viewCenter = [0,0,6], followHead = false;
const session = crypto.randomUUID();
const enabled = side => $(side === 0 ? 'left-enabled' : 'right-enabled').checked;
function options() {
  return { scenario:$('scenario').value, speed:+$('speed').value, huntSpeed:+$('hunt-speed').value, turn:+$('turn').value,
    targetMotion:$('target-motion').value, depth:+$('depth').value, background:$('background').checked, target:$('target').checked,
    distractor:$('distractor').checked, occluder:$('occluder').checked };
}
function geometry() {
  const [columns, rows] = $('density').value.split(',').map(Number);
  const baseline = +$('baseline').value, yaw = +$('yaw').value;
  return { columns, rows, baseline, yaw, key: `${session}:${revision}:${columns}:${rows}:${baseline}:${yaw}` };
}
function pauseCaption() { $('pause').textContent = finished ? (hunter?'Ещё одна охота':'Повторить опыт') : paused ? 'Продолжить опыт' : 'Пауза опыта'; }
function rebuild() {
  cameraView=null;revision++; time=0; finished=false; records=[]; hits=0; hypotheses=0; outside=0;
  const g = geometry();
  eyes = [-1,1].map(side => makeEye(side,g.columns,g.rows,g.baseline,g.yaw));
  latest = null; estimate = null; previewWorld=worldAt(0,options());
  hunter=options().scenario==='hunt'?new Hunter({speed:options().huntSpeed}):null;
  frameHunt=!!hunter;
  if(hunter){distance=13;azimuth=-.95;elevation=.32}
  outcome=null;pendingContact=null;
  $('left-count').textContent = $('right-count').textContent = `${g.columns*g.rows} фасеток`;
  $('scenario-summary').textContent = {
    hunt:'Захват движущейся цели → сопровождение → сближение. Курс задаёт зрительный дирижёр.',
    fixed:'Голова неподвижна; цель движется на фоне неподвижного мира.',
    turn:'Весь мир неподвижен, включая цель. Вращается только голова.',
    flight:'Полёт вперёд; после 6 s плавно включается поворот головы.',
  }[options().scenario];
  $('speed').disabled=options().scenario!=='flight';
  $('turn').disabled=options().scenario==='fixed'||!!hunter;
  $('hunt-speed-field').hidden=!hunter;$('flight-speed-field').hidden=!!hunter;
  $('baseline-value').textContent=(+$('baseline').value).toFixed(1);
  $('depth-value').textContent=$('depth').value;
  $('yaw-value').textContent=`${$('yaw').value}°`;
  $('speed-value').textContent=(+$('speed').value).toFixed(2);
  $('hunt-speed-value').textContent=(+$('hunt-speed').value).toFixed(1);
  $('restart').textContent=hunter?'Новая охота':'Новый опыт';
  $('turn-value').textContent=`${$('turn').value}°`;
  pauseCaption(); updateStatus();
}
for (const id of ['scenario','target-motion','speed','hunt-speed','turn','density','baseline','yaw','depth','left-enabled','right-enabled','occluder','distractor','background','target'])
  $(id).addEventListener('input',rebuild);
$('oracle').addEventListener('input',updateStatus);
$('pause').onclick=()=>{if(finished){rebuild();paused=false}else paused=!paused;pauseCaption()};
$('restart').onclick=()=>{paused=false;rebuild()};
$('home').onclick=()=>{azimuth=-1;elevation=.46;distance=22;viewCenter=[0,0,6];followHead=false;frameHunt=false};
$('eyes-view').onclick=()=>{azimuth=.15;elevation=.15;distance=5.4;followHead=true;frameHunt=false};
$('hunt-view').onclick=()=>{frameHunt=true;followHead=false;azimuth=-.95;elevation=.32;distance=13};
scene.addEventListener('pointerdown',event=>{drag=[event.clientX,event.clientY];scene.setPointerCapture(event.pointerId)});
scene.addEventListener('pointermove',event=>{
  if(!drag)return;
  azimuth-=(event.clientX-drag[0])*.006;
  elevation=Math.max(.06,Math.min(1.25,elevation+(event.clientY-drag[1])*.005));
  drag=[event.clientX,event.clientY];
});
scene.addEventListener('pointerup',()=>{drag=null});
scene.addEventListener('pointercancel',()=>{drag=null});
scene.addEventListener('wheel',event=>{event.preventDefault();distance=Math.max(3.5,Math.min(38,distance+event.deltaY*.015))},{passive:false});
$('export').onclick=()=>{
  const g=geometry();
  const recording={format:hunter?'dragonfly.hunt-trial.v1':'dragonfly.flight-trial.v1',options:options(),outcome,
    calibration:{columns:g.columns,rows:g.rows,baseline:g.baseline,eye_yaw_degrees:g.yaw},
    model_step_s:STEP,duration_s:DURATION,error_tolerance:ERROR_TOLERANCE,
    notes:hunter?'Software tracking/controller; ideal motor odometry. Target truth is collision/evaluation-only.':
      'Pose and target are evaluation-only. Estimates are head-relative. No ego-motion compensation.',frames:records};
  const url=URL.createObjectURL(new Blob([JSON.stringify(recording)],{type:'application/json'}));
  const link=document.createElement('a');link.href=url;link.download=`dragonfly-${options().scenario}.json`;link.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
};
async function acquire() {
  if(paused && latest){setTimeout(acquire,100);return}
  const g=geometry(), requestRevision=revision, captureEyes=eyes, captureTime=time;
  const world=worldAt(captureTime,options());
  if(hunter)world.pose=hunter.pose;
  const opticalEyes=captureEyes.map(eye=>poseEye(eye,world.pose));
  const samples=opticalEyes.map(eye=>sampleEye(eye,world.objects));
  const packet=ingressPacket({sequence:++sequence,time:captureTime,columns:g.columns,rows:g.rows,
    geometry:g.key,samples,enabled:[enabled(0),enabled(1)]});
  const start=performance.now();let failed=false;
  try {
    const response=await fetch(`${API_BASE}/api/v1/dragonfly/frame`,{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(packet),signal:AbortSignal.timeout(30000)});
    const result=await response.json();
    if(!response.ok)throw new Error(result.error || `HTTP ${response.status}`);
    if(requestRevision===revision) {
      const nerves=[result.left,result.right];
      // Inference gets head-frame calibration, never the true world pose.
      const vision=hunter?hunter.observe({eyes:captureEyes,nerves,samples,time:captureTime}):null;
      const groups=vision?vision.groups:nerves.map((nerve,i)=>candidates(captureEyes[i],nerve,samples[i]));
      estimate=vision?vision.estimate:fuse(groups[0],groups[1],estimate);
      const targetHead=world.targetWorld ? toHead(world.targetWorld,world.pose) : null;
      const evaluation=hunter?evaluateHuntHypothesis(estimate?.point??null,world):
        evaluateHypothesis(estimate?.point??null,targetHead);
      const changes=samples.map((s,i)=>changedFacets(latest?.samples[i],s));
      latest={world,samples,nerves,groups,result,eyes:opticalEyes,time:captureTime,evaluation,changes,visionState:vision?.state};
      records.push({time_s:captureTime,ingress:packet,nerves:result,
        estimate_head:estimate?.point ?? null,vision_state:vision?.state,
        motor:hunter?{odometry:world.pose,velocity:hunter.velocity.slice(),command:hunter.command}:undefined,
        oracle:{pose:world.pose,target_world:world.targetWorld,target_head:targetHead,...evaluation}});
      hypotheses+=Number(!!estimate);hits+=Number(evaluation.hit);outside+=Number(evaluation.falseHypothesis);
      $('connection').textContent='DECIMA × 2 / СОЕДИНЕНО';$('error').textContent='';
      if(pendingContact){outcome=pendingContact;finished=true;paused=true}
      else if(captureTime>=DURATION){finished=true;paused=true;if(hunter)outcome={kind:'timeout',time_s:captureTime}}
      else {
        const nextTime=Math.min(DURATION,Math.round((captureTime+STEP)*1000)/1000);
        if(hunter) {
          const before=hunter.pose.position;
          hunter.advance(STEP);
          const nextWorld=worldAt(nextTime,options());
          const contact=huntContact(before,hunter.pose.position,world,nextWorld);
          if(contact)pendingContact={...contact,time_s:captureTime+contact.fraction*(nextTime-captureTime)};
        }
        time=nextTime;
      }
      pauseCaption();updateStatus();
    }
  } catch(error) {
    failed=true;latest=null;estimate=null;
    $('connection').textContent='НЕТ СОЕДИНЕНИЯ';$('error').textContent=`Сервер Dragonfly: ${error.message}`;updateStatus();
  }
  setTimeout(acquire,failed?1000:Math.max(20,STEP*1000-(performance.now()-start)));
}
function updateStatus() {
  const count=Number(enabled(0))+Number(enabled(1));
  const huntState={search:'Поиск движения',tracking:'Цель захвачена',predicting:'Краткий прогноз',lost:'Цель потеряна · торможение'};
  $('cortex-state').textContent=!latest?'Ожидание':count===0?'Оба нерва отключены':count===1?'Монокулярный режим':
    hunter?(huntState[latest.visionState]??'Поиск'):estimate?'Стереогипотеза':'Нет стереопары';
  $('hunt-banner').hidden=!hunter;
  $('hunt-banner').className=outcome?.kind==='hit'?'hunt-banner success':'hunt-banner';
  $('hunt-banner').textContent=outcome?.kind==='hit'?`ПЕРЕХВАТ! Цель №${outcome.targetId==='target-2'?2:1} поражена · ${outcome.time_s.toFixed(2)} s`:
    outcome?.kind==='collision'?'ПРЕПЯТСТВИЕ · полёт остановлен':outcome?.kind==='timeout'?'Опыт завершён без контакта':
    `${hunter?.safety==='avoiding'?'ОБХОД ПРЕПЯТСТВИЯ · ':''}${huntState[latest?.visionState]??'Поиск движения'} · ${hunter?length(hunter.velocity).toFixed(1):'0'} ед./s`;
  $('control-mode').textContent=hunter?(hunter.safety==='avoiding'?'Обход препятствия по двум глазам':'Курс по зрению · программный дирижёр'):'Заданный маршрут · контрольный опыт';
  $('position').textContent=estimate?estimate.point.map(x=>x.toFixed(1)).join(' / '):'--';
  $('residual').textContent=estimate?estimate.residual.toFixed(2):'--';
  $('angle').textContent=estimate?`${(estimate.convergence*180/Math.PI).toFixed(1)}°`:'--';
  $('latency').textContent=latest?`${latest.result.elapsed_ms.toFixed(1)} ms`:'--';
  $('sequence').textContent=records.length;
  $('model-time').textContent=`${(latest?.time??0).toFixed(1)} / ${DURATION.toFixed(1)} s`;
  $('trial-progress').value=latest?.time??0;
  $('scene-mode').textContent=SCENARIOS[options().scenario];
  const pose=latest?.world.pose;
  $('head-position').textContent=pose?pose.position.map(v=>v.toFixed(2)).join(' / '):'--';
  $('head-angles').textContent=pose?[pose.yaw,pose.pitch,pose.roll].map(a=>(a*180/Math.PI).toFixed(1)).join(' / '):'--';
  $('retinal-change').textContent=latest?latest.changes.join(' / '):'--';
  $('target-error').textContent=latest&&$('oracle').checked&&latest.evaluation.error!==null?latest.evaluation.error.toFixed(2):'--';
  $('hit-count').textContent=`${hits} / ${hypotheses}`;$('outside-count').textContent=outside;
  ['left','right'].forEach((name,i)=>{
    const n=latest?.nerves[i];
    $(`${name}-state`).textContent=!n?'Ожидание':!n.enabled?`Нерв отключён · ${n.flashes} flash`:
      `${n.facets.length} выделенных · ${n.motion_events} событий движения · ${n.flashes} flash`;
  });
}

function fit(canvas) {
  const rect = canvas.getBoundingClientRect(), ratio = Math.min(2,window.devicePixelRatio || 1);
  const w = Math.round(rect.width*ratio), h = Math.round(rect.height*ratio);
  if (canvas.width !== w || canvas.height !== h) { canvas.width=w; canvas.height=h; }
  return [w,h];
}
function hex(context,x,y,rx,ry,fill,stroke) {
  context.beginPath();
  for (let k=0;k<6;k++) {
    const a=k*Math.PI/3;
    const px=x+Math.cos(a)*rx, py=y+Math.sin(a)*ry;
    if (k===0) context.moveTo(px,py); else context.lineTo(px,py);
  }
  context.closePath(); context.fillStyle=fill; context.fill();
  if (stroke) { context.strokeStyle=stroke; context.lineWidth=.5; context.stroke(); }
}
function drawRetina(i) {
  const canvas = $(i ? 'right-retina' : 'left-retina'), context = canvas.getContext('2d');
  const [w,h]=fit(canvas), eye=eyes[i], nerve=latest?.nerves[i];
  context.clearRect(0,0,w,h);
  const active = new Set(nerve?.facets || []), samples=latest?.samples[i];
  const dx=w/(eye.columns+1), dy=h/(eye.rows+1);
  eye.facets.forEach((facet,id) => {
    const value=samples?.[id] || 0;
    const fill = !enabled(i) ? '#202a2e' : active.has(id) ? colors[i] : value ? '#687b70' : '#1c2b30';
    const selected=hunter&&estimate&&(i?estimate.right:estimate.left)?.ids?.includes(id);
    hex(context, (facet.x+.6+(facet.y%2)*.45)*dx,(eye.rows-facet.y-.4)*dy,
      dx*.52,dy*.55,selected?'#dba5ff':fill,'#2a3d41');
  });
}

function drawScene() {
  const [w,h]=fit(scene);ctx.clearRect(0,0,w,h);
  const world=latest?.world || previewWorld, pose=world.pose;
  const opticalEyes=latest?.eyes || eyes.map(e=>poseEye(e,pose));
  let center=followHead?pose.position:viewCenter,cameraDistance=distance;
  if(hunter&&frameHunt) {
    const aim=estimate?.point??[0,.5,8],range=Math.min(14,length(aim));
    center=toWorld(mul(unit(aim),range*.45),pose);
    cameraDistance=Math.max(6,Math.min(distance,5+range*.65));
  }
  let offset=[cameraDistance*Math.cos(elevation)*Math.sin(azimuth),cameraDistance*Math.sin(elevation),cameraDistance*Math.cos(elevation)*Math.cos(azimuth)];
  if(followHead||(hunter&&frameHunt))offset=rotate(offset,pose);
  const cameraDesired=add(center,offset),now=performance.now();
  const blend=1-Math.exp(-Math.min(.1,(now-cameraStamp)/1000)/.18);cameraStamp=now;
  // Display only: smooth discrete pose/disparity updates without changing optics.
  if(hunter&&frameHunt&&!drag) {
    cameraView=cameraView?{camera:add(mul(cameraView.camera,1-blend),mul(cameraDesired,blend)),
      center:add(mul(cameraView.center,1-blend),mul(center,blend))}:{camera:cameraDesired,center};
  } else cameraView=null;
  const camera=cameraView?.camera??cameraDesired;center=cameraView?.center??center;
  const forward=unit(sub(center,camera));
  const right=unit(cross(forward,[0,1,0])), up=cross(right,forward), focal=Math.min(w,h)*1.3;
  function project(p) {
    const rel=sub(p,camera),z=dot(rel,forward);
    return z>.1?{x:w/2+dot(rel,right)*focal/z,y:h*.49-dot(rel,up)*focal/z,z}:null;
  }
  function line(a,b,color,width=1,dash=[]) {
    const p=project(a),q=project(b);if(!p||!q)return;
    ctx.beginPath();ctx.moveTo(p.x,p.y);ctx.lineTo(q.x,q.y);ctx.strokeStyle=color;
    ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);
  }
  function label(point,text,color) {
    const p=project(point);if(!p)return;
    ctx.font=`${Math.max(11,w/90)}px monospace`;ctx.fillStyle=color;ctx.fillText(text,p.x+9,p.y-10);
  }
  const shapes=[];
  function polygon(points,fill,stroke=null) {
    const vertices=points.map(project);if(vertices.some(p=>!p))return;
    shapes.push({z:vertices.reduce((sum,p)=>sum+p.z,0)/vertices.length,draw(){
      ctx.beginPath();vertices.forEach((p,k)=>k?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.closePath();
      ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=.6;ctx.stroke()}
    }});
  }
  function sphere(object) {
    const p=project(object.center);if(!p)return;
    shapes.push({z:p.z,draw(){
      const r=focal*object.radius/p.z;
      const gradient=ctx.createRadialGradient(p.x-r*.3,p.y-r*.35,r*.05,p.x,p.y,r);
      gradient.addColorStop(0,object.color||'#425247');gradient.addColorStop(1,'#17241f');
      ctx.fillStyle=gradient;ctx.beginPath();ctx.arc(p.x,p.y,r,0,Math.PI*2);ctx.fill();
    }});
  }
  for(const object of world.objects) {
    if(object.kind!=='plane'){sphere(object);continue}
    if(!tileCache.has(object))tileCache.set(object,planeTiles(object));
    for(const tile of tileCache.get(object)) {
      const center=mul(tile.reduce(add,[0,0,0]),.25), value=surfaceDarkness(object,center);
      const shade=Math.round(172-value*8);
      polygon(tile,`rgb(${shade-8},${shade+5},${shade})`,'#384c42');
    }
  }
  // Body/wings are a diagram of the observer; self-occlusion is not modelled.
  for(const side of [-1,1]) for(const z of [-.8,-1.8])
    polygon([[side*.15,-.25,z],[side*2.8,-.1,z-.1],[side*2.3,-.15,z-.7],[side*.2,-.3,z-.5]].map(p=>toWorld(p,pose)),
      '#bed5c24a','#89ad9980');
  for(const z of [-.8,-1.3,-1.8,-2.2])sphere({center:toWorld([0,-.25,z],pose),radius:.24,color:'#5c7967'});
  sphere({center:toWorld([0,-.15,.1],pose),radius:.35,color:'#8dab70'});
  for(let i=0;i<2;i++) {
    const eye=opticalEyes[i],samples=latest?.samples[i],active=new Set(latest?.nerves[i].facets||[]);
    const radius=.73,step=Math.min(220/eye.columns,140/eye.rows)*Math.PI/180;
    eye.facets.forEach((facet,id)=>{
      const d=facet.direction,position=add(eye.origin,mul(d,radius));
      if(dot(d,sub(camera,position))<0)return;
      const u=unit(cross(d,Math.abs(d[1])>.95?[1,0,0]:[0,1,0])),v=cross(d,u);
      const points=Array.from({length:6},(_,k)=>{const a=k*Math.PI/3;return add(position,mul(add(mul(u,Math.cos(a)),mul(v,Math.sin(a))),radius*step*.52))});
      const shade=.3+.7*Math.max(0,dot(d,unit([-1,2,1])));
      const fill=!enabled(i)?'#273137':active.has(id)?colors[i]:samples?.[id]?'#638578':
        i===0?`rgb(${18+shade*16},${45+shade*65},${48+shade*54})`:`rgb(${48+shade*67},${37+shade*41},${28+shade*25})`;
      polygon(points,fill,'#17282c');
    });
  }
  shapes.sort((a,b)=>b.z-a.z).forEach(s=>s.draw());
  if($('oracle').checked) {
    for(let j=Math.max(1,records.length-80);j<records.length;j++) {
      const a=records[j-1].oracle,b=records[j].oracle;
      line(a.pose.position,b.pose.position,'#b6ed7680',1.5,[3,4]);
      if(a.target_world&&b.target_world)line(a.target_world,b.target_world,'#b6ed7650',1,[3,5]);
    }
    for(const object of world.objects.filter(huntTargetId)) {
      const p=project(object.center);
      if(p){ctx.beginPath();ctx.arc(p.x,p.y,Math.max(8,focal*.7/p.z),0,Math.PI*2);ctx.strokeStyle='#c9df9f';ctx.lineWidth=1;ctx.stroke()}
      if(outcome?.kind!=='hit')label(object.center,`ЦЕЛЬ №${huntTargetId(object)==='target-2'?2:1} / эталон`,'#c9df9f');
    }
    line(pose.position,toWorld([0,0,2],pose),'#b6ed76',2);
  }
  const cortex=toWorld([0,-.2,-1.7],pose);
  for(let i=0;i<2;i++) {
    const eye=opticalEyes[i];let previous=eye.origin;
    for(let k=1;k<=16;k++) {
      const t=k/16,p=toWorld(add(mul(eyes[i].origin,1-t),mul([0,-.2,-1.7],t)),pose);
      p[1]-=.4*Math.sin(Math.PI*t);line(previous,p,enabled(i)?colors[i]:'#475458',2);previous=p;
    }
    label(add(eye.origin,rotate([i?.4:-.8,1,0],pose)),i?'R / 02':'L / 01',colors[i]);
    if(!hunter)for(const group of latest?.groups[i]||[])line(eye.origin,add(eye.origin,mul(rotate(group.bearing,pose),18)),i?'#ffbc7860':'#66dfc560',1,[5,5]);
  }
  const cp=project(cortex);if(cp){ctx.strokeStyle='#b6ed76';ctx.lineWidth=1.5;ctx.strokeRect(cp.x-6,cp.y-6,12,12)}
  label(toWorld([0,-.7,-1.7],pose),'CONDUCTOR','#b6ed76');
  if(hunter?.avoid) {
    line(pose.position,hunter.avoid.waypoint,'#ffd484',2,[4,5]);
    label(hunter.avoid.waypoint,'ОБХОД','#ffd484');
  }
  if(estimate) {
    const point=toWorld(estimate.point,pose);
    for(let i=0;i<2;i++)line(opticalEyes[i].origin,point,colors[i],1.5);
    const p=project(point);if(p){ctx.beginPath();ctx.arc(p.x,p.y,10,0,Math.PI*2);ctx.strokeStyle='#dba5ff';ctx.lineWidth=2;ctx.stroke()}
    if(outcome?.kind!=='hit')label(point,hunter?(estimate.predicted?'ПРОГНОЗ':'СОПРОВОЖДЕНИЕ'):'STEREO ?','#dba5ff');
  }
  if(outcome?.kind==='hit') {
    const p=project(outcome.point);
    if(p){ctx.strokeStyle='#e3f09d';ctx.lineWidth=3;ctx.beginPath();ctx.arc(p.x,p.y,25+4*Math.sin(performance.now()*.008),0,Math.PI*2);ctx.stroke();
      for(let k=0;k<8;k++){const a=k*Math.PI/4;ctx.beginPath();ctx.moveTo(p.x+32*Math.cos(a),p.y+32*Math.sin(a));ctx.lineTo(p.x+44*Math.cos(a),p.y+44*Math.sin(a));ctx.stroke()}}
    label(outcome.point,`КОНТАКТ С ЦЕЛЬЮ №${outcome.targetId==='target-2'?2:1}`,'#e3f09d');
  }
}

function render() { drawScene(); drawRetina(0); drawRetina(1); requestAnimationFrame(render); }
rebuild(); render(); acquire();
