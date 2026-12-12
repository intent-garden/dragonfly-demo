// Software attention and kinematic controller. Inputs: calibrated eyes,
// Level16 samples, Decima contrast events, and self-integrated motor odometry.
// No scene objects, target coordinates, object IDs, or collision oracle here.
import {add,sub,mul,dot,length,unit,cross,toWorld,toHead,triangulate} from './model.js';

const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const angle=(a,b)=>Math.acos(clamp(dot(unit(a),unit(b)),-1,1));

export function huntComponents(eye,nerve,samples) {
  if(!nerve.enabled)return [];
  const visited=new Set(),groups=[];
  // Decima supplies the seeds; the host restores the contiguous plateau
  // around each seed so a growing object's interior is not lost at approach.
  for(const seed of [...nerve.facets].sort((a,b)=>samples[b]-samples[a])) {
    if(visited.has(seed))continue;
    const threshold=Math.max(1,samples[seed]-1),ids=[seed];visited.add(seed);
    for(let k=0;k<ids.length;k++) {
      const {x,y}=eye.facets[ids[k]];
      for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++) {
        const xx=x+dx,yy=y+dy,id=yy*eye.columns+xx;
        if(xx<0||xx>=eye.columns||yy<0||yy>=eye.rows||visited.has(id)||samples[id]<threshold||samples[id]>samples[seed]+1)continue;
        visited.add(id);ids.push(id);
      }
    }
    if(ids.length>eye.facets.length*.65)continue;
    let bearing=[0,0,0],mass=0;
    for(const id of ids){bearing=add(bearing,mul(eye.facets[id].direction,samples[id]));mass+=samples[id]}
    if(mass)groups.push({origin:eye.origin,bearing:unit(bearing),count:ids.length,mass,ids,intensity:mass/ids.length,
      angularRadius:Math.max(...ids.map(id=>angle(bearing,eye.facets[id].direction)))+eye.acceptance,
      angularCell:Math.max(220/eye.columns,140/eye.rows)*Math.PI/180});
  }
  return groups.sort((a,b)=>b.mass-a.mass).slice(0,24);
}

export function huntPairs(groups) {
  const pairs=[];
  for(const left of groups[0])for(const right of groups[1]) {
    if(Math.abs(left.intensity-right.intensity)>1.1)continue;
    const pair=triangulate(left,right);
    if(!pair||pair.point[2]<.15)continue;
    const range=length(pair.point),cell=Math.max(left.angularCell,right.angularCell);
    // Error in a facet direction scales with distance; a fixed .65-world-unit
    // epipolar cutoff incorrectly drops quantized, otherwise valid pairs.
    const angularResidual=pair.residual/Math.max(range,1);
    if(angularResidual>cell*1.1)continue;
    const sizeMismatch=Math.abs(Math.log((left.count+.5)/(right.count+.5)));
    pairs.push({...pair,angularResidual,cell,sizeMismatch});
  }
  return pairs;
}

export class Hunter {
  constructor({speed=4}={}) {
    this.speed=speed;this.pose={position:[0,0,0],yaw:0,pitch:0,roll:0};
    this.velocity=[0,0,0];this.track=null;this.pending=[];this.state='search';
    this.lastTime=null;this.observation=null;this.command={velocity:[0,0,0]};
    this.hazards=[];this.avoid=null;this.safety='clear';this.cautionUntil=0;
  }
  observe({eyes,nerves,samples,time}) {
    const groups=eyes.map((e,i)=>huntComponents(e,nerves[i],samples[i]));
    const pairs=huntPairs(groups),dt=this.lastTime===null?.1:Math.max(.001,time-this.lastTime);
    this.lastTime=time;this.observation=null;
    if(this.track) {
      const predicted=add(this.track.point,mul(this.track.velocity,dt));
      const headPrediction=toHead(predicted,this.pose),range=length(headPrediction);
      const ranked=pairs.filter(pair=>Math.abs(pair.left.intensity-this.track.pair.left.intensity)<=1.1&&
        Math.abs(pair.right.intensity-this.track.pair.right.intensity)<=1.1).map(pair=>{
        const directionError=angle(pair.point,headPrediction);
        const rangeError=Math.abs(Math.log(Math.max(.2,length(pair.point))/Math.max(.2,range)));
        return {pair,directionError,rangeError,score:directionError*5+rangeError*.2+pair.angularResidual};
      }).filter(p=>p.directionError<Math.max(.12,p.pair.cell*1.8)&&p.rangeError<1.1)
        .sort((a,b)=>a.score-b.score);
      const matched=ranked[0]?.pair;
      if(matched) {
        const raw=toWorld(matched.point,this.pose),old=this.track.point;
        // Bound quantized disparity changes; direction is more reliable than depth.
        const delta=sub(raw,old),limit=Math.max(.5,range*.18);
        const bounded=add(old,mul(delta,Math.min(1,limit/Math.max(length(delta),1e-9))));
        const point=add(mul(predicted,.45),mul(bounded,.55));
        let velocity=mul(sub(point,old),1/dt);
        velocity=mul(velocity,Math.min(1,3/Math.max(length(velocity),1e-9)));
        this.track={...this.track,point,velocity:add(mul(this.track.velocity,.75),mul(velocity,.25)),lastSeen:time,pair:matched};
        this.observation=matched;this.state='tracking';
      } else if(time-this.track.lastSeen<=.4) {
        this.track.point=predicted;this.state='predicting';
      } else {
        this.track=null;this.pending=[];this.state='lost';
      }
    }
    if(!this.track) {
      const ranked=pairs.filter(p=>Math.max(p.left.count,p.right.count)<=18)
        .map(pair=>({pair,score:angle(pair.point,[0,0,1])+pair.angularResidual+pair.sizeMismatch*.04}))
        .sort((a,b)=>a.score-b.score);
      const next=[],ready=[];
      // Acquire motion while hovering. A moving observer must first brake:
      // otherwise stationary scenery could satisfy a retinal-motion trigger.
      if(length(this.velocity)<.15)for(const {pair,score} of ranked) {
        const old=this.pending.map(p=>({p,error:angle(pair.left.bearing,p.pair.left.bearing)+angle(pair.right.bearing,p.pair.right.bearing)}))
          .filter(v=>v.error<pair.cell*3&&Math.abs(v.p.pair.left.intensity-pair.left.intensity)<=1.1&&
            Math.abs(v.p.pair.right.intensity-pair.right.intensity)<=1.1)
          .sort((a,b)=>a.error-b.error)[0]?.p;
        const item=old&&time-old.start<1.2?{...old,pair,seen:old.seen+1}:
          {start:time,pair,first:pair,seen:1};
        next.push(item);
        const movement=Math.min(angle(pair.left.bearing,item.first.left.bearing),angle(pair.right.bearing,item.first.right.bearing));
        if(item.seen>=3&&time-item.start>=.2&&movement>pair.cell*.2)ready.push({pair,score});
      }
      this.pending=next;
      const candidate=ready.sort((a,b)=>a.score-b.score)[0]?.pair;
      if(candidate){
        this.track={point:toWorld(candidate.point,this.pose),velocity:[0,0,0],lastSeen:time,pair:candidate};
        this.observation=candidate;this.state='tracking';
      }
    }
    // Separate obstacle perception from target attention. Geometry comes only
    // from binocular image components, never scene objects or collision truth.
    const hazards=[];
    for(const pair of pairs) {
      if(pair.left===this.observation?.left||pair.right===this.observation?.right)continue;
      if(this.track&&Math.abs(pair.left.intensity-this.track.pair.left.intensity)<=1.1&&
        angle(pair.point,toHead(this.track.point,this.pose))<pair.cell*2)continue;
      if(Math.min(pair.left.count,pair.right.count)<3||pair.sizeMismatch>.8||pair.angularResidual>pair.cell*.7)continue;
      const extent=Math.max(pair.left.angularRadius,pair.right.angularRadius);
      if(extent>.65)continue; // broad connected ground/wall patterns aren't spheres
      const point=toWorld(pair.point,this.pose),range=length(pair.point);
      if(range>15)continue;
      const radius=Math.max(length(sub(pair.point,pair.left.origin))*Math.sin(pair.left.angularRadius),
                            length(sub(pair.point,pair.right.origin))*Math.sin(pair.right.angularRadius));
      const old=this.hazards.filter(h=>Math.abs(h.intensity-pair.left.intensity)<1.1&&
        length(sub(h.point,point))<Math.max(.8,radius*.8)).sort((a,b)=>length(sub(a.point,point))-length(sub(b.point,point)))[0];
      hazards.push({point:old?add(mul(old.point,.7),mul(point,.3)):point,
        radius:old?Math.max(old.radius*.98,radius):radius,intensity:pair.left.intensity,
        seen:old?old.seen+1:1,lastSeen:time,pose:this.pose,
        silhouettes:[pair.left,pair.right].map((g,i)=>({origin:g.origin,aperture:eyes[i].acceptance,
          bearings:g.ids.map(id=>eyes[i].facets[id].direction)}))});
    }
    this.hazards=[...hazards,...this.hazards.filter(h=>time-h.lastSeen<.6&&
      !hazards.some(n=>length(sub(n.point,h.point))<Math.max(.8,n.radius*.8)))].filter(h=>
      !this.track||Math.abs(h.intensity-this.track.pair.left.intensity)>1.1||
      angle(sub(h.point,this.pose.position),sub(this.track.point,this.pose.position))>this.track.pair.cell*3);
    const estimate=this.track?{...this.track.pair,point:toHead(this.track.point,this.pose),
      predicted:this.state==='predicting',age:time-this.track.lastSeen}:null;
    return {groups,estimate,state:this.state};
  }
  advance(dt) {
    let desired=[0,0,0];
    if(!this.track){this.avoid=null;this.safety='clear'}
    if(this.track) {
      const range=length(sub(this.track.point,this.pose.position));
      const cruise=Math.min(this.speed,this.lastTime<this.cautionUntil?4:this.speed);
      const lead=Math.min(.5,range/Math.max(cruise,1)*.25);
      const aim=add(this.track.point,mul(this.track.velocity,lead));
      let destination=aim;
      const forward=unit(sub(aim,this.pose.position));
      const obstacles=this.hazards.filter(h=>h.seen>=2);
      const blocking=obstacles.filter(h=>{
        const offset=sub(h.point,this.pose.position),along=dot(offset,forward);
        if(along<=0||along>=range)return false;
        const crossing=toHead(add(this.pose.position,mul(forward,along)),h.pose);
        // Test the actual image silhouette in BOTH eyes. Treating every ground
        // checker patch as a sphere creates fictitious obstacles above the floor.
        return h.silhouettes.every(s=>{
          const ray=sub(crossing,s.origin),margin=s.aperture+Math.atan2(.44+.35,length(ray));
          return Math.min(...s.bearings.map(b=>angle(b,ray)))<margin;
        });
      }).sort((a,b)=>length(sub(a.point,this.pose.position))-length(sub(b.point,this.pose.position)));
      if(this.avoid&&(length(sub(this.avoid.waypoint,this.pose.position))<.6||
        dot(sub(this.pose.position,this.avoid.center),this.avoid.forward)>.4))this.avoid=null;
      if(!this.avoid&&blocking.length) {
        const obstacle=blocking[0],right=unit(cross([0,1,0],forward)),up=unit(cross(forward,right));
        const candidates=[right,mul(right,-1),up,mul(up,-1)].map(side=>{
          const waypoint=add(obstacle.point,mul(side,obstacle.radius+.44+.9));
          const cost=length(sub(waypoint,this.pose.position))+length(sub(aim,waypoint));
          return {waypoint,cost};
        }).sort((a,b)=>a.cost-b.cost);
        this.avoid={waypoint:candidates[0].waypoint,center:obstacle.point,forward};
      }
      if(this.avoid){destination=this.avoid.waypoint;this.cautionUntil=this.lastTime+2}
      this.safety=this.avoid?'avoiding':'clear';
      // A sharp detour requires a smaller turn radius than fast pursuit.
      const approachSpeed=Math.min(this.speed,Math.max(2.5,range*1.5),this.lastTime<this.cautionUntil?4:this.speed);
      desired=mul(unit(sub(destination,this.pose.position)),approachSpeed*(this.state==='predicting'?.6:1));
    }
    const dv=sub(desired,this.velocity),maxChange=8*dt;
    this.velocity=add(this.velocity,mul(dv,Math.min(1,maxChange/Math.max(length(dv),1e-9))));
    let yaw=this.pose.yaw,pitch=this.pose.pitch;
    if(length(this.velocity)>.1) {
      const targetYaw=Math.atan2(this.velocity[0],this.velocity[2]);
      let error=targetYaw-yaw;while(error>Math.PI)error-=2*Math.PI;while(error< -Math.PI)error+=2*Math.PI;
      yaw+=clamp(error,-2.5*dt,2.5*dt);
      const targetPitch=-Math.atan2(this.velocity[1],Math.hypot(this.velocity[0],this.velocity[2]));
      pitch+=clamp(targetPitch-pitch,-2*dt,2*dt);
    }
    this.command={velocity:desired.slice(),safety:this.safety,waypoint:this.avoid?.waypoint??null};
    this.pose={position:add(this.pose.position,mul(this.velocity,dt)),yaw,pitch,roll:0};
    return this.pose;
  }
}
