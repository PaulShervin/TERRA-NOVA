import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createAgent } from '../src/warehouse/fleet/agent.js';

const DT = 0.05;
const base = { id: 'a1', speed: 1.2, hx: 0.5, hy: 0.4, height: 1, stopDist: 2.4, radius: 0.6 };
const blocker = (id, x, y) => ({ id, x, y, radius: 0.6 });

function runFor(agent, seconds, others = () => []) {
  const trace = [];
  const n = Math.round(seconds / DT);
  for (let i = 0; i < n; i++) {
    agent.update(DT, others(i * DT, agent));
    trace.push({ x: agent.state.x, y: agent.state.y, v: agent.state.v, mode: agent.mode, wp: agent.waypoint });
  }
  return trace;
}

test('follows waypoints in order and loops', () => {
  const wps = [{ x: 0, y: 0 }, { x: 6, y: 0 }, { x: 6, y: 6 }];
  const ag = createAgent({ ...base, wps });
  const visited = [];
  for (const t of runFor(ag, 40)) if (!visited.length || visited.at(-1) !== t.wp) visited.push(t.wp);
  assert.deepEqual(visited.slice(0, 4), [wps[1], wps[2], wps[0], wps[1]], 'cycles 1,2,0,1');
  assert.deepEqual([ag.state.x, ag.state.y].map((v) => Number.isFinite(v)), [true, true]);
});

test('dwells at a stop for the requested time and fires hooks once', () => {
  const calls = [];
  const wps = [{ x: 0, y: 0 }, { x: 3, y: 0, dwell: 2, tag: 'drop' }, { x: 0, y: 0 }];
  const ag = createAgent({ ...base, wps, hooks: { act: (wp) => calls.push(wp.tag) } });
  const trace = runFor(ag, 12);
  const dwellSteps = trace.filter((t) => t.mode === 'act' && t.wp === wps[1]).length;
  assert.ok(dwellSteps * DT >= 1.9 && dwellSteps * DT <= 2.2, `dwelled ${dwellSteps * DT}s`);
  assert.equal(calls.filter((t) => t === 'drop').length, 1);
  const first = trace.find((t) => t.mode === 'act');
  assert.ok(Math.hypot(first.x - 3, first.y) < 0.25, 'dwell happens at the waypoint');
  assert.equal(first.v, 0);
});

test('yields to a blocker ahead, then resumes when it leaves', () => {
  const wps = [{ x: 0, y: 0 }, { x: 20, y: 0 }];
  const ag = createAgent({ ...base, wps });
  const blk = blocker('forklift_x', 6, 0);
  let present = true;
  const trace = runFor(ag, 4, () => (present ? [blk] : []));
  const maxX = Math.max(...trace.map((t) => t.x));
  assert.ok(maxX < blk.x - blk.radius, `stopped short of blocker (maxX ${maxX.toFixed(2)})`);
  assert.ok(trace.at(-1).v < 0.05, 'standing still');
  const xHeld = ag.state.x;
  present = false;
  runFor(ag, 3);
  assert.ok(ag.state.x > xHeld + 1.5, 'resumed driving');
});

test('ignores objects that are not in its path cone', () => {
  const ag = createAgent({ ...base, wps: [{ x: 0, y: 0 }, { x: 15, y: 0 }] });
  runFor(ag, 6, () => [blocker('p', 3, 4)]);
  assert.ok(ag.state.x > 5);
});

test('never ignores the robot, even after the deadlock timeout', () => {
  const ag = createAgent({ ...base, wps: [{ x: 0, y: 0 }, { x: 20, y: 0 }] });
  const robot = blocker('robot', 6, 0);
  const trace = runFor(ag, 15, () => [robot]);
  assert.ok(Math.max(...trace.map((t) => t.x)) < robot.x - robot.radius, 'never drove into the robot');
  assert.ok(trace.at(-1).v < 0.05);
});

test('breaks a symmetric deadlock with a non-robot blocker after ~5 s', () => {
  const ag = createAgent({ ...base, wps: [{ x: 0, y: 0 }, { x: 20, y: 0 }] });
  const other = blocker('amr_other', 6, 0);
  const trace = runFor(ag, 4.5, () => [other]);
  assert.ok(trace.at(-1).v < 0.05, 'waits at first');
  runFor(ag, 8, () => [other]);
  assert.ok(ag.state.x > 4.5, 'eventually creeps on past the timeout');
});

test('reversing waypoint drives backwards (dir = -1) and syncs the collider', () => {
  const ag = createAgent({ ...base, wps: [{ x: 0, y: 0 }, { x: 5, y: 0 }, { x: 2, y: 0, rev: true }] });
  const trace = runFor(ag, 12);
  assert.ok(trace.some((t) => t.wp.rev && t.v > 0.1));
  assert.equal(ag.collider.id, 'a1');
  assert.ok(Math.abs(ag.collider.cx - ag.state.x) < 1e-9);
});
