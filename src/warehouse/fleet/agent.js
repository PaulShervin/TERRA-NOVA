// Waypoint-following mover shared by AMRs, forklifts and people. Pure logic (no Three.js) so it can run headless.
// Handles: smooth steering, optional reversing legs, facing + owner hooks at stops, and polite yielding to anything ahead.
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const TOL = 0.22;

/**
 * spec.wps: [{x, y, rev?, face?, dwell?, ...owner fields}]; the agent starts on wps[0] and loops through the list.
 * hooks: prepare(wp, dt)->bool, act(wp), finish(wp, dt)->bool (all optional, called at each stop).
 */
export function createAgent(spec) {
  const {
    id, wps, speed = 1.2, turnRate = 2.0, stopDist = 2.4, cone = 0.9, radius = 0.6,
    hx, hy, height, cat = 'vehicle', centreX = 0, pivot = true, hooks = {},
  } = spec;
  const first = wps[0];
  const next0 = wps[1 % wps.length];
  const s = { x: first.x, y: first.y, yaw: Math.atan2(next0.y - first.y, next0.x - first.x), v: 0, dir: 1 };
  let idx = wps.length > 1 ? 1 : 0;
  let mode = 'move'; // move | face | prep | act | post
  let timer = 0, blockedT = 0, ignoreT = 0;
  const collider = { t: 'b', hx, hy, c: 1, s: 0, z0: 0, z1: height, cat, id, dyn: true, cx: 0, cy: 0, x0: 0, x1: 0, y0: 0, y1: 0 };

  const syncCollider = () => {
    const c = Math.cos(s.yaw), sn = Math.sin(s.yaw);
    collider.cx = s.x + c * centreX; collider.cy = s.y + sn * centreX; collider.c = c; collider.s = sn;
    const ex = Math.abs(c) * hx + Math.abs(sn) * hy, ey = Math.abs(sn) * hx + Math.abs(c) * hy;
    collider.x0 = collider.cx - ex; collider.x1 = collider.cx + ex; collider.y0 = collider.cy - ey; collider.y1 = collider.cy + ey;
  };
  syncCollider();

  const advance = () => { idx = (idx + 1) % wps.length; mode = 'move'; timer = 0; };

  const swept = Math.hypot(hx, hy) + 0.55 + 0.25; // a body turning in place sweeps this radius
  /** True while the mapping robot is inside the swept circle: never rotate into it. */
  const robotInSweep = (others) => others.some((o) => o.id === 'robot' && Math.hypot(o.x - s.x, o.y - s.y) < swept);

  function blockedBy(others, dirSign, onlyRobot = false) {
    const mx = Math.cos(s.yaw) * dirSign, my = Math.sin(s.yaw) * dirSign;
    for (const o of others) {
      if (o.id === id || (onlyRobot && o.id !== 'robot')) continue;
      const dx = o.x - s.x, dy = o.y - s.y;
      const d = Math.hypot(dx, dy);
      if (d > stopDist + o.radius || d < 1e-6) continue;
      if ((dx * mx + dy * my) / d > Math.cos(cone)) return true;
    }
    return false;
  }

  function update(dt, others) {
    const wp = wps[idx];
    if (mode === 'move') {
      const dx = wp.x - s.x, dy = wp.y - s.y, dist = Math.hypot(dx, dy);
      if (dist < TOL) { s.v = 0; mode = wp.face !== undefined ? 'face' : 'prep'; return; }
      const dirSign = wp.rev ? -1 : 1;
      const err = wrap(Math.atan2(dy, dx) + (wp.rev ? Math.PI : 0) - s.yaw);
      if (!robotInSweep(others)) s.yaw = wrap(s.yaw + clamp(err, -turnRate * dt, turnRate * dt));
      const align = Math.max(0, Math.cos(err));
      let vt = Math.min(speed, 0.45 + dist * 1.1) * (pivot ? (Math.abs(err) > 0.6 ? 0 : align) : Math.max(0.35, align));
      if (ignoreT > 0) ignoreT -= dt;
      if (blockedBy(others, dirSign, ignoreT > 0)) {
        vt = 0; blockedT += dt;
        if (blockedT > 5) { ignoreT = 3; blockedT = 0; } // break symmetric deadlocks
      } else blockedT = 0;
      s.v += clamp(vt - s.v, -3 * dt, 1.6 * dt);
      s.dir = dirSign;
      s.x += Math.cos(s.yaw) * s.v * dirSign * dt;
      s.y += Math.sin(s.yaw) * s.v * dirSign * dt;
    } else {
      s.v = 0;
      if (mode === 'face') {
        const err = wrap(wp.face - s.yaw);
        if (!robotInSweep(others)) s.yaw = wrap(s.yaw + clamp(err, -turnRate * 0.7 * dt, turnRate * 0.7 * dt));
        if (Math.abs(err) < 0.04) mode = 'prep';
      } else if (mode === 'prep') {
        if (!hooks.prepare || hooks.prepare(wp, dt)) { hooks.act?.(wp); mode = 'act'; timer = 0; }
      } else if (mode === 'act') {
        timer += dt;
        if (timer >= (wp.dwell ?? 0)) mode = 'post';
      } else if (mode === 'post') {
        if (!hooks.finish || hooks.finish(wp, dt)) advance();
      }
    }
    syncCollider();
  }

  return { id, state: s, collider, radius, update, get waypoint() { return wps[idx]; }, get mode() { return mode; } };
}
