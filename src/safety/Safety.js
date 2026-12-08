// Dynamic-object handling for the mapping robot. Two separate layers, as on real AMRs:
//   1. MAP layer     - movers (> 0.3 m/s) are kept OUT of the static occupancy map (otherwise they smear ghost walls).
//                      Objects that stop for > 1 s are "confirmed static" and DO enter the map, so the planner routes around them.
//   2. SAFETY layer  - every tracked mover is predicted 3 s ahead (constant velocity) and compared with the robot's own
//                      predicted path: time-to-collision < 3 s -> slow, < 1.2 s or inside the stop zone -> stop.
// Detections stand in for a 3D object detector (class + instance box centre); here they come from the simulator's ray-cast ids.
const DYN = new Set(['person', 'vehicle']);

export const SAFETY_CFG = {
  horizon: 3.0, // s: prediction look-ahead ("the 2-3 s window")
  step: 0.2,
  robotR: 0.55, // m
  clearance: 0.9, // m: required surface-to-surface gap along the predicted paths
  stopTtc: 1.2, // s
  stopR: 1.2, // m: hard stop zone (surface distance 0.5 m, ahead of the robot)
  slowR: 3.5, // m: warning zone for movers
  movingV: 0.3, // m/s: above this a track is a mover
  stillV: 0.15, // m/s: below this for stillFor seconds it becomes static
  stillFor: 1.0,
  confirmAge: 1.2, // s: a new object is held out of the map until we know whether it moves
  slowScale: 0.35,
  nominalV: 0.8, // m/s assumed robot speed when it is currently stopped
};

export function createSafety(cfg = {}) {
  const C = { ...SAFETY_CFG, ...cfg };
  const tracks = new Map();
  const state = { level: 'clear', scale: 1, filter: true, enabled: true, threat: null, tracks: [], excludedPoints: 0, integratedPoints: 0 };

  function dynLookup(world) {
    const m = new Map();
    for (const it of world.items) if (it.dyn) m.set(it.id, it);
    return m;
  }

  function observe(time, hits, pose, lookup) {
    const counts = new Map();
    for (const h of hits) if (DYN.has(h[3]) && h[4] != null) counts.set(h[4], (counts.get(h[4]) ?? 0) + 1);
    for (const [id, n] of counts) {
      const it = n >= 2 ? lookup.get(id) : null;
      if (!it) continue;
      let tr = tracks.get(id);
      if (!tr) {
        tr = { id, cat: it.cat, born: time, hist: [], x: it.cx, y: it.cy, vx: 0, vy: 0, speed: 0, moving: false, stillSince: null, r: Math.max(it.hx, it.hy), lastSeen: time, state: 'new' };
        tracks.set(id, tr);
      }
      tr.x = it.cx; tr.y = it.cy; tr.lastSeen = time;
      tr.box = { hx: it.hx, hy: it.hy, c: it.c, s: it.s }; // detector's oriented 3D box
      tr.hist.push({ t: time, x: tr.x, y: tr.y });
      while (tr.hist.length > 1 && tr.hist[0].t < time - 1.5) tr.hist.shift();
      const o = tr.hist[0], span = time - o.t;
      if (span >= 0.6) { tr.vx = (tr.x - o.x) / span; tr.vy = (tr.y - o.y) / span; }
      tr.speed = Math.hypot(tr.vx, tr.vy);
      if (tr.speed > C.movingV) { tr.moving = true; tr.stillSince = null; }
      else if (tr.speed < C.stillV) {
        if (tr.moving) { tr.stillSince ??= time; if (time - tr.stillSince >= C.stillFor) tr.moving = false; }
      }
      tr.state = tr.moving ? 'moving' : time - tr.born < C.confirmAge ? 'new' : 'static';
    }
    for (const [id, tr] of tracks) if (time - tr.lastSeen > 1.5) tracks.delete(id);
    assess(pose);
  }

  /** Gap between the robot's body circle and the object's oriented box (m); box centre displaced by (ox, oy). */
  function boxGap(px, py, tr, ox = 0, oy = 0) {
    const b = tr.box, ex = px - (tr.x + ox), ey = py - (tr.y + oy);
    const lx = b.c * ex + b.s * ey, ly = -b.s * ex + b.c * ey;
    return Math.hypot(Math.max(Math.abs(lx) - b.hx, 0), Math.max(Math.abs(ly) - b.hy, 0)) - C.robotR;
  }

  function assess(pose) {
    const hx = Math.cos(pose.yaw), hy = Math.sin(pose.yaw);
    const v = Math.max(pose.v ?? 0, C.nominalV);
    let level = 'clear', threat = null;
    const rank = { clear: 0, slow: 1, stop: 2 };
    const raise = (lv, tr, info) => { if (rank[lv] > rank[level]) { level = lv; threat = { track: tr, ...info }; } };
    for (const tr of tracks.values()) {
      const dx = tr.x - pose.x, dy = tr.y - pose.y, d0 = Math.hypot(dx, dy);
      tr.dist = d0;
      tr.ahead = d0 > 1e-6 && (dx * hx + dy * hy) / d0 > 0.5;
      tr.ttc = null; tr.minGap = null;
      if (d0 > 14) continue;
      const surf0 = boxGap(pose.x, pose.y, tr);
      if (tr.ahead && surf0 < (tr.moving ? 0.5 : 0.25)) { raise('stop', tr, { tMin: 0, gap: surf0, why: 'inside stop zone' }); continue; }
      if (tr.state === 'static') continue; // confirmed static objects live in the map; the planner handles them
      let tMin = 0, gapMin = Infinity;
      for (let t = 0; t <= C.horizon + 1e-9; t += C.step) {
        const rx = pose.x + hx * v * t, ry = pose.y + hy * v * t;
        const ox = tr.x + (tr.moving ? tr.vx * t : 0), oy = tr.y + (tr.moving ? tr.vy * t : 0);
        const gap = boxGap(rx, ry, tr, ox - tr.x, oy - tr.y);
        if (gap < gapMin) { gapMin = gap; tMin = t; }
      }
      tr.minGap = gapMin;
      if (gapMin < C.clearance) {
        tr.ttc = tMin;
        raise(tMin < C.stopTtc ? 'stop' : 'slow', tr, { tMin, gap: gapMin, why: tMin < C.stopTtc ? 'collision predicted < 1.2 s' : 'collision predicted < 3 s' });
      } else if (tr.moving && tr.ahead && d0 < C.slowR) raise('slow', tr, { tMin: null, gap: gapMin, why: 'mover in warning zone' });
    }
    if (!state.enabled) { level = 'clear'; threat = null; }
    state.level = level; state.threat = threat;
    state.holdExplorer = level === 'stop' && !!threat?.track.moving; // only wait for movers; static blockers are re-planned around
    state.scale = level === 'stop' ? 0 : level === 'slow' ? C.slowScale : 1;
    state.tracks = [...tracks.values()];
  }

  /** Mark rays/hits on movers (or still-unconfirmed objects) as non-obstacles so they never enter the static map. */
  function filterScan(rays, hits) {
    let ex = 0, kept = 0;
    const drop = (id) => { const tr = tracks.get(id); return state.filter && tr && (tr.state === 'moving' || tr.state === 'new'); };
    const outRays = rays.map((r) => {
      if (!r.hit || !DYN.has(r.cat)) return r;
      if (drop(r.id)) { ex++; return { ...r, hit: false }; }
      kept++;
      return r;
    });
    const outHits = hits.filter((h) => !(DYN.has(h[3]) && drop(h[4])));
    state.excludedPoints = ex; state.integratedPoints = kept;
    return { rays: outRays, hits: outHits };
  }

  return { state, config: C, observe, filterScan, dynLookup, tracks, reset: () => { tracks.clear(); state.level = 'clear'; state.scale = 1; state.threat = null; state.tracks = []; } };
}
