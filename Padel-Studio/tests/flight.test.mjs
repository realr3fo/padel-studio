import assert from 'node:assert/strict';
import test from 'node:test';
import { acceleration, INERTIA_RATIO, rebound, rotate, simulateFlight, strike } from '../dist/flight.js';

// Sampled from the exported contact and the preceding 110 ms of racket motion.
const radius = .0335;
const time = 1.85;
const position = [-2.41946697,2.44892716,-4.32837439];
const orientation = [Math.sin(.18),0,0,Math.cos(.18)];
const spinIn = [0,0,5];
const velocityIn = [-1.78891548,-3.50693860,-5.35151708];
const normal = [.269534,-.169016,.948043];
const brush = [.16883850,.18236375,.21318436];
const launch = strike(velocityIn,spinIn,normal,brush,radius);
const setup = { time, until:3.88, position, orientation, radius, ...launch };
const flight = simulateFlight(setup);
const { net, floor, glass, exit } = flight.events;
const length = vector => Math.hypot(...vector);
const dot = (a,b) => a.reduce((sum,value,i) => sum+value*b[i],0);
const diff = (a,b) => a.map((value,i) => value-b[i]);
const close = (actual,expected,tolerance=1e-8) =>
  assert.ok(Math.abs(actual-expected)<tolerance,`${actual} / ${expected}`);
const energy = ({velocity,spin}) => dot(velocity,velocity)+INERTIA_RATIO*radius**2*dot(spin,spin);

test('drag opposes motion and topspin bends the flight down without adding speed', () => {
  const withSpin = acceleration(launch.velocity,launch.spin);
  const withoutSpin = acceleration(launch.velocity,[0,0,0]);
  const magnus = diff(withSpin,withoutSpin);
  assert.ok(dot(launch.velocity,diff(withoutSpin,[0,-9.81,0]))<0);
  close(dot(launch.velocity,magnus),0);
  assert.ok(magnus[1]<0);
  const noSpin = simulateFlight({ ...setup, spin:[0,0,0] });
  assert.ok(noSpin.at(2.15).position[1]>flight.at(2.15).position[1]);
  const noSpinExit = noSpin.events.exit;
  assert.ok(!noSpinExit || noSpinExit.before.position[1]+radius<3,
    'Removing launch spin should prevent this shot from clearing the side rail');
});

test('floor and glass rebounding conserve orientation while friction changes spin', () => {
  for (const [event,axis,ratio,friction] of [[floor,1,.76,.52],[glass,2,.78,.21]]) {
    const { before, after } = event;
    close(after.velocity[axis]/before.velocity[axis],-ratio);
    assert.ok(energy(after)<energy(before));
    const tangent = after.impulse.filter((_,i) => i!==axis);
    assert.ok(length(tangent)<=Math.abs(after.impulse[axis])*friction+1e-10);
    assert.ok(length(diff(after.spin,before.spin))>10);
    assert.deepEqual(after.orientation,before.orientation);
    assert.deepEqual(flight.at(after.time).orientation,after.orientation);
    const beforeContact = flight.at(after.time-1e-7);
    const afterContact = flight.at(after.time+1e-7);
    assert.ok(length(diff(beforeContact.orientation,afterContact.orientation))<1e-4);
  }
  const bounce = rebound([0,-6,0],[0,20,0],radius,{normal:[0,1,0],restitution:.76,friction:.52});
  assert.equal(bounce.impulse[0],0);
  assert.equal(bounce.impulse[2],0);
  assert.deepEqual(bounce.spin,[0,20,0]);
});

test('the simulated ball clears the net and side rail and contacts the back glass', () => {
  const netHeight = x => .88+.04*(x/5)**2;
  for (let t=net.after.time-.004; t<=net.after.time+.004; t+=.0002) {
    const [x,y,z] = flight.at(t).position;
    if (Math.abs(z)<=radius+.022) assert.ok(y-radius>netHeight(x)+.022);
  }
  close(floor.after.position[1],radius);
  assert.ok(floor.after.position[2]>5.9 && floor.after.position[2]<6.95);
  close(glass.after.position[2],10-radius);
  assert.ok(glass.after.position[1]+radius<3);
  assert.ok(floor.after.time<glass.after.time && glass.after.time<exit.after.time);
  close(exit.after.position[0],5);
  for (let t=exit.after.time-.018; t<=exit.after.time+.018; t+=.0002) {
    const [x,y,z] = flight.at(t).position;
    if (Math.abs(x-5)<=radius+.024) assert.ok(y-radius>3.022 && z>0 && z<10);
  }
});

test('arbitrary seeks give the same ball path and unit quaternion as sequential sampling', () => {
  const first = flight.at(2.413271);
  for (const time of [2.67,1.9,3.8,2.04,3.1234,1.87]) {
    const sample = flight.at(time);
    assert.ok(sample.position.every(Number.isFinite));
    close(length(sample.orientation),1);
  }
  assert.deepEqual(first,flight.at(2.413271));
  assert.deepEqual(first,simulateFlight(setup).at(2.413271));
  assert.ok(length(diff(rotate(orientation,spinIn,-.01),orientation))>0);
});
