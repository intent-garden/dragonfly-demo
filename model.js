// Geometric retina and cortical reference. Tile physics executes on the server.
export const add = (a, b) => a.map((v, i) => v + b[i]);
export const sub = (a, b) => a.map((v, i) => v - b[i]);
export const mul = (a, s) => a.map(v => v * s);
export const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
export const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
export const length = a => Math.hypot(...a);
export const unit = a => mul(a, 1 / (length(a) || 1));
const rad = d => d * Math.PI / 180;

// Head -> world rigid transform: yaw(Y), pitch(X), roll(Z), in radians.
export function rotate(vector, pose, inverse = false) {
  const { yaw = 0, pitch = 0, roll = 0 } = pose;
  const axes = inverse ? [[1,-yaw],[0,-pitch],[2,-roll]] : [[2,roll],[0,pitch],[1,yaw]];
  let [x,y,z] = vector;
  for (const [axis, angle] of axes) {
    const c = Math.cos(angle), s = Math.sin(angle);
    if (axis === 0) [y,z] = [c*y-s*z,s*y+c*z];
    if (axis === 1) [x,z] = [c*x+s*z,-s*x+c*z];
    if (axis === 2) [x,y] = [c*x-s*y,s*x+c*y];
  }
  return [x,y,z];
}
export const toWorld = (point, pose) => add(pose.position, rotate(point,pose));
export const toHead = (point, pose) => rotate(sub(point,pose.position),pose,true);
export function poseEye(eye, pose) {
  return { ...eye, origin: toWorld(eye.origin,pose),
    facets: eye.facets.map(f => ({ ...f, direction: rotate(f.direction,pose) })) };
}

export function makeEye(side, columns, rows, baseline, yaw = 35) {
  const facets = [];
  for (let y = 0; y < rows; y++) for (let x = 0; x < columns; x++) {
    const az = rad(-110 + 220 * (x + .5 + (y % 2 ? .25 : -.25)) / columns + side * yaw);
    const el = rad(-70 + 140 * (y + .5) / rows);
    const direction = [Math.sin(az)*Math.cos(el), Math.sin(el), Math.cos(az)*Math.cos(el)];
    facets.push({ direction, x, y });
  }
  return { origin: [side * baseline / 2, 0, 0], facets, columns, rows,
    acceptance: rad(Math.min(220 / columns, 140 / rows) * .48) };
}

export function raySphere(origin, direction, object) {
  const offset = sub(origin, object.center);
  const b = dot(offset, direction), c = dot(offset, offset) - object.radius ** 2;
  const disc = b*b-c;
  if (disc < 0) return Infinity;
  const near = -b - Math.sqrt(disc), far = -b + Math.sqrt(disc);
  return near > 0 ? near : far > 0 ? far : Infinity;
}

export function rayPlane(origin, direction, plane) {
  const denominator = dot(plane.normal,direction);
  if (Math.abs(denominator) < 1e-9) return Infinity;
  const t = dot(plane.normal,sub(plane.point,origin))/denominator;
  if (t <= 1e-6) return Infinity;
  const local = sub(add(origin,mul(direction,t)),plane.point);
  const u=dot(local,plane.u), v=dot(local,plane.v), b=plane.bounds;
  return b && (u<b[0] || u>b[1] || v<b[2] || v>b[3]) ? Infinity : t;
}
export function surfaceDarkness(object, point) {
  if (object.kind !== 'plane') return object.darkness;
  const local=sub(point,object.point), size=object.cell;
  const parity=((Math.floor(dot(local,object.u)/size)+Math.floor(dot(local,object.v)/size))%2+2)%2;
  return object.shades[parity];
}

export function sampleEye(eye, objects) {
  // Seven subrays approximate a facet's angular aperture. Max darkness preserves
  // small targets; this is an explicit engineering sampler, not photoreceptor physics.
  return eye.facets.map(({ direction }) => {
    const u = unit(cross(direction, Math.abs(direction[1]) > .95 ? [1,0,0] : [0,1,0]));
    const v = cross(direction, u);
    let darkness = 0;
    for (let k = -1; k < 6; k++) {
      const angle = k * Math.PI / 3;
      const ray = k < 0 ? direction : unit(add(direction,
        mul(add(mul(u, Math.cos(angle)), mul(v, Math.sin(angle))), Math.tan(eye.acceptance))));
      let nearest = Infinity, value = 0;
      for (const object of objects) {
        const distance = object.kind === 'plane' ? rayPlane(eye.origin,ray,object) : raySphere(eye.origin, ray, object);
        if (distance < nearest) {
          nearest = distance;
          value = surfaceDarkness(object,add(eye.origin,mul(ray,distance)));
        }
      }
      darkness = Math.max(darkness, value);
    }
    return darkness;
  });
}

export function candidates(eye, nerve, samples) {
  if (!nerve.enabled) return [];
  const remaining = new Set(nerve.facets);
  const threshold = Math.cos(eye.acceptance * 4.3);
  const groups = [];
  while (remaining.size) {
    const first = remaining.values().next().value;
    remaining.delete(first);
    const group = [first];
    for (let k = 0; k < group.length; k++) {
      for (const id of remaining) if (dot(eye.facets[id].direction, eye.facets[group[k]].direction) > threshold) {
        remaining.delete(id); group.push(id);
      }
    }
    if (group.length > 18) continue;
    let bearing = [0,0,0], mass = 0;
    for (const id of group) {
      const weight = samples[id];
      bearing = add(bearing, mul(eye.facets[id].direction, weight)); mass += weight;
    }
    if (mass) groups.push({ origin: eye.origin, bearing: unit(bearing), count: group.length, mass });
  }
  return groups.sort((a,b) => b.mass-a.mass).slice(0, 4);
}

export function triangulate(left, right) {
  const u = left.bearing, v = right.bearing, w = sub(left.origin, right.origin);
  const b = dot(u,v), denominator = 1-b*b;
  if (denominator < .0004) return null;
  const d = dot(u,w), e = dot(v,w);
  const t = (b*e-d)/denominator, s = (e-b*d)/denominator;
  if (t <= 0 || s <= 0 || t > 80 || s > 80) return null;
  const p = add(left.origin, mul(u,t)), q = add(right.origin, mul(v,s));
  return { point: mul(add(p,q), .5), residual: length(sub(p,q)), left, right,
    convergence: Math.acos(Math.min(1, Math.max(-1,b))) };
}

export function fuse(left, right, previous = null) {
  let best = null;
  for (const a of left) for (const b of right) {
    const pair = triangulate(a,b);
    if (!pair || pair.residual > .65) continue;
    const continuity = previous ? Math.min(10, length(sub(pair.point, previous.point))) * .04 : 0;
    const score = pair.residual + continuity;
    if (!best || score < best.score) best = { ...pair, score };
  }
  return best;
}
