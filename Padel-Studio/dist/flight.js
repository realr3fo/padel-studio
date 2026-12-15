// Court-local coordinates, SI units, and illustrative ball/surface coefficients.
const GRAVITY = [0,-9.81,0];
const DRAG = .020;
const MAGNUS = .00065;
export const INERTIA_RATIO = .55; // Moment of inertia divided by mass × radius².
const STEP = .001;
const FLOOR = { normal:[0,1,0], restitution:.76, friction:.52 };
const GLASS = { normal:[0,0,-1], restitution:.78, friction:.21 };

const magnitude = v => Math.hypot(...v);
const scale = (v, s) => v.map(x => x*s);
const add = (a, b) => a.map((x,i) => x+b[i]);
const dot = (a, b) => a.reduce((sum,x,i) => sum+x*b[i],0);
const cross = ([x,y,z], [a,b,c]) => [y*c-z*b,z*a-x*c,x*b-y*a];
const tangent = (v, normal) => add(v,scale(normal,-dot(v,normal)));

export function acceleration(velocity, spin) {
  return add(add(GRAVITY,scale(velocity,-DRAG*magnitude(velocity))),scale(cross(spin,velocity),MAGNUS));
}

export function strike(velocity, spin, normal, brush, radius) {
  // Prescribe the racket's impulse per unit ball mass. The exported face and brush set its direction.
  const brushing = tangent(brush,normal);
  const brushSpeed = magnitude(brushing);
  const normalImpulse = scale(normal,39.5);
  const impulse = brushSpeed ? add(normalImpulse,scale(brushing,6.9/brushSpeed)) : normalImpulse;
  return {
    velocity:add(velocity,impulse),
    spin:add(spin,scale(cross(normal,impulse),-1/(INERTIA_RATIO*radius))),
  };
}

export function rebound(velocity, spin, radius, {normal,restitution,friction}) {
  const approach = dot(velocity,normal);
  if (approach>=0) return { velocity, spin, impulse:[0,0,0] };
  const arm = scale(normal,-radius);
  const slip = tangent(add(velocity,cross(spin,arm)),normal);
  const normalImpulse = -(1+restitution)*approach;
  const slipSpeed = magnitude(slip);
  const slipFraction = slipSpeed
    ? Math.min(INERTIA_RATIO/(1+INERTIA_RATIO),friction*normalImpulse/slipSpeed)
    : 0;
  const impulse = add(scale(normal,normalImpulse),scale(slip,-slipFraction));
  return {
    velocity:add(velocity,impulse),
    spin:add(spin,scale(cross(arm,impulse),1/(INERTIA_RATIO*radius*radius))),
    impulse,
  };
}

export function rotate(orientation, spin, elapsed) {
  const rate = magnitude(spin);
  if (!rate || !elapsed) return orientation;
  const halfAngle = rate*elapsed/2;
  const vector = scale(spin,Math.sin(halfAngle)/rate);
  const scalar = Math.cos(halfAngle);
  const prior = orientation.slice(0,3);
  const xyz = add(add(scale(prior,scalar),scale(vector,orientation[3])),cross(vector,prior));
  return [...xyz,scalar*orientation[3]-dot(vector,prior)];
}

function advance(state, dt) {
  const { position, velocity, spin } = state;
  const midpoint = add(velocity,scale(acceleration(velocity,spin),dt/2));
  return {
    position:add(position,scale(midpoint,dt)),
    velocity:add(velocity,scale(acceleration(midpoint,spin),dt)),
  };
}

export function simulateFlight({time, until, position, velocity, spin, orientation, radius}) {
  const samples = [{ time, position, velocity, spin, orientation }];
  const events = {};
  const planes = [
    { name:'net', axis:2, level:0, direction:1 },
    { name:'floor', axis:1, level:radius, direction:-1, surface:FLOOR },
    { name:'glass', axis:2, level:10-radius, direction:1, surface:GLASS },
    { name:'exit', axis:0, level:5, direction:1 },
  ];
  let state = samples[0];
  let nextTick = time+STEP;
  while (state.time<until) {
    const dt = Math.min(nextTick,until)-state.time;
    let elapsed = dt;
    let next = advance(state,dt);
    let hit;
    for (const plane of planes) {
      if (events[plane.name]) continue;
      const {axis,level,direction} = plane;
      if ((state.position[axis]-level)*direction>=0 || (next.position[axis]-level)*direction<0) continue;
      // Subdivide the current step at the first event and advance the rest from its new state.
      let lo = 0, hi = elapsed;
      for (let i=0; i<24; i++) {
        const mid = (lo+hi)/2;
        if ((advance(state,mid).position[axis]-level)*direction<0) lo = mid;
        else hi = mid;
      }
      elapsed = hi;
      next = advance(state,elapsed);
      hit = plane;
    }
    const before = {
      ...next, time:state.time+elapsed, spin:state.spin,
      orientation:rotate(state.orientation,state.spin,elapsed),
    };
    state = before;
    if (hit) {
      before.position[hit.axis] = hit.level;
      if (hit.surface) {
        // The modeled glass ends at three metres. A higher shot would miss this surface.
        if (hit.name!=='glass' || before.position[1]<3) {
          state = {
            ...before, incomingVelocity:before.velocity,
            ...rebound(before.velocity,before.spin,radius,hit.surface),
          };
        }
      }
      events[hit.name] = { before, after:state };
    }
    samples.push(state);
    if (elapsed===dt) nextTick += STEP;
  }

  function at(time) {
    if (time<=samples[0].time) return samples[0];
    if (time>=samples.at(-1).time) return samples.at(-1);
    let lo = 0, hi = samples.length-1;
    while (lo+1<hi) {
      const mid = (lo+hi)>>1;
      if (samples[mid].time<=time) lo = mid;
      else hi = mid;
    }
    const a = samples[lo], b = samples[hi];
    const elapsed = time-a.time;
    const fraction = elapsed/(b.time-a.time);
    return {
      position:a.position.map((x,i) => x+(b.position[i]-x)*fraction),
      velocity:a.velocity.map((x,i) => x+((b.incomingVelocity ?? b.velocity)[i]-x)*fraction),
      spin:a.spin,
      orientation:rotate(a.orientation,a.spin,elapsed),
    };
  }
  return { at, events };
}
