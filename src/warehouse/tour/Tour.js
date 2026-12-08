// Guided demo tour: smooth scripted camera + on-screen captions. Restores the user's sim settings when it ends.
import * as THREE from 'three';
import { TOUR_STEPS } from './tourSteps.js';

const smoother = (x) => { const k = Math.min(1, Math.max(0, x)); return k * k * k * (k * (k * 6 - 15) + 10); };
const v3 = ([x, y, z]) => new THREE.Vector3(x, z, -y); // ROS -> three
const lerp3 = (a, b, k) => (b ? [a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k] : a);
const isVehicle = (a) => a.id.startsWith('amr') || a.id.startsWith('fork');

export function createTour({ env, tracker, safetyViz, onDownload, onShowKpi, onRunningChange = () => {} }) {
  const camera = env.cameraRig.camera, controls = env.cameraRig.controls;
  const steps = TOUR_STEPS;
  const $ = (id) => document.getElementById(id);

  // --- UI ---------------------------------------------------------------------------------------------------
  const btn = document.createElement('button');
  btn.id = 'tour-btn'; btn.className = 'panel'; btn.title = 'Guided demo tour (about 90 s)';
  btn.innerHTML = '&#9654; Demo tour';
  document.body.appendChild(btn);
  const card = document.createElement('aside');
  card.id = 'tour-card'; card.className = 'panel'; card.hidden = true;
  card.innerHTML = `<div class="tk"></div><h3></h3><p></p><div class="tl"></div><div class="tbar"><i></i></div>
    <div class="tbtn"><button data-t="next">Skip step &#9654;</button><button data-t="stop">Stop tour (Esc)</button></div>`;
  document.body.appendChild(card);
  const sum = document.createElement('aside');
  sum.id = 'tour-summary'; sum.className = 'panel'; sum.hidden = true;
  document.body.appendChild(sum);
  const q = (s) => card.querySelector(s);

  // --- state ------------------------------------------------------------------------------------------------
  let running = false, idx = 0, t = 0, last = 0, raf = 0, saved = null, from = null, liveHtml = '', kpiCache = null, kpiFrame = -1, frameNo = 0;
  const state = {};

  const ctx = {
    env, state, safety: env.mapper.safety.state,
    get robot() { return env.driver.pose; },
    get kpi() { if (kpiFrame !== frameNo) { kpiCache = tracker.snapshot(); kpiFrame = frameNo; } return kpiCache; },
    agent: (id) => env.fleet.agents.find((a) => a.id === id),
    eventCount: () => tracker.eventCount(),
    setSim(v) { env.mapper.setSimSpeed(v); const s = $('simspeed'); if (s) s.value = String(v); },
    showAvoidance(on) { safetyViz.setVisible(on); const c = $('avoid-viz'); if (c) c.checked = on; },
    stageConflict() { // fallback only: put the robot nose-to-nose with the nearest moving vehicle
      const p = ctx.robot;
      const movers = env.fleet.agents.filter((a) => isVehicle(a) && a.mode === 'move' && a.state.v > 0.3);
      if (!movers.length) return;
      const a = movers.sort((m, n) => Math.hypot(m.state.x - p.x, m.state.y - p.y) - Math.hypot(n.state.x - p.x, n.state.y - p.y))[0].state;
      env.driver.teleport(a.x + Math.cos(a.yaw) * 4.5, a.y + Math.sin(a.yaw) * 4.5, a.yaw + Math.PI);
    },
  };

  // Frame the subject above the caption card: shift the projection window down (the rig's resize() restores it).
  const frameAboveCaption = (on) => {
    const stageEl = document.getElementById('stage'), w = stageEl?.clientWidth ?? window.innerWidth, h = stageEl?.clientHeight ?? window.innerHeight;
    if (on) camera.setViewOffset(w, h, w > 1100 ? 120 : 0, 90, w, h); else env.cameraRig.resize(w, h);
    camera.updateProjectionMatrix();
  };

  function goStep(i) {
    idx = i; t = 0;
    from = { pos: camera.position.clone(), target: controls.target.clone(), fov: camera.fov };
    const s = steps[i];
    s.onEnter?.(ctx);
    liveHtml = '';
    sum.hidden = !s.summary;
    frameAboveCaption(!s.summary);
    card.hidden = !!s.summary;
    if (s.summary) { renderSummary(); return; }
    q('.tk').textContent = `${i + 1} / ${steps.length - 1} · ${s.kicker}`;
    q('h3').textContent = s.title;
    q('p').textContent = s.text;
    q('.tl').innerHTML = '';
  }

  function renderSummary() {
    const k = tracker.snapshot(), th = k.throughput, m = k.mapping, sf = k.safety, f = k.fleet;
    sum.innerHTML = `<h2>Run summary <small>${k.simSeconds.toFixed(0)} s of simulated time</small></h2>
      <div class="sbig"><div><span>${m.coveragePct} %</span>map coverage</div><div><span>${m.distanceM} m</span>explored on its own</div>
      <div><span>${sf.slowEvents} / ${sf.stopEvents}</span>slow / stop events</div><div><span>${f.utilisationPct} %</span>fleet utilisation</div></div>
      <ul>
        <li><b>Label-free semantic 3D mapping</b> &ndash; a LiDAR point map (${m.points.toLocaleString()} points) coloured by height or semantic class, built with no hand-labelled data.</li>
        <li><b>GPS-denied active exploration</b> &ndash; the robot chose its own frontiers from LiDAR only: ${m.coveragePct} % of the hall mapped, ${m.distanceM} m driven.</li>
        <li><b>Dynamic-obstacle handling</b> &ndash; movers are tracked, kept out of the static map and predicted 3 s ahead: ${sf.slowEvents} slow and ${sf.stopEvents} stop events so far.</li>
        <li><b>Operations running alongside</b> &ndash; ${th.palletsMovedByForklifts} pallets moved, ${th.amrTotesDelivered} AMR totes, ${th.parcelsThroughSortGate} parcels sorted, ${th.cartonsPalletized ?? 'n/a'} cartons palletized, ${th.dockArrivals} truck arrivals.</li>
      </ul>
      <small>Numbers are live session values. In this simulator the semantic classes come from ray-cast ids; the geometric label-free segmenter is shown in the cave environment.</small>
      <div class="tbtn"><button data-t="report">Download run report</button><button data-t="kpi">Open KPI dashboard</button><button data-t="replay">Replay tour</button><button data-t="stop">Close</button></div>`;
  }

  function frame(now) {
    raf = requestAnimationFrame(frame);
    frameNo += 1;
    const dt = Math.min(0.5, (now - last) / 1000); last = now;
    t += dt;
    const s = steps[idx];
    const g = s.cam(ctx, t, s);
    const span = s.dur || 1;
    const dk = Math.min(1, t / span);
    const pos = v3(lerp3(g.pos, g.pos2, dk)), tgt = v3(lerp3(g.target ?? g.pos, g.target2, dk));
    const e = smoother(t / (s.move ?? 2.5));
    camera.position.lerpVectors(from.pos, pos, e);
    controls.target.lerpVectors(from.target, g.target ? tgt : controls.target, e);
    const fov = from.fov + ((g.fov ?? from.fov) - from.fov) * e;
    if (Math.abs(fov - camera.fov) > 1e-3) { camera.fov = fov; camera.updateProjectionMatrix(); }
    controls.update();
    if (s.summary) return;
    const holding = s.hold ? s.hold(ctx, t) : false;
    const html = s.live ? s.live(ctx) : '';
    if (html !== liveHtml) { liveHtml = html; q('.tl').innerHTML = html; }
    q('.tbar i').style.width = `${(100 * (idx + Math.min(1, t / s.dur))) / (steps.length - 1)}%`;
    if (t >= s.dur && (!holding || t >= (s.maxDur ?? s.dur))) goStep(idx + 1);
  }

  function start() {
    if (running) return;
    running = true;
    saved = {
      speed: Number($('simspeed')?.value ?? 1), mode: env.mapper.getMode(), follow: !!$('follow')?.checked,
      avoidViz: $('avoid-viz')?.checked ?? true,
    };
    env.setFollow(false);
    controls.enabled = false;
    if (saved.mode !== 'explore') { env.mapper.setMode('explore'); const m = $('mode'); if (m) m.value = 'explore'; }
    btn.innerHTML = '&#9632; Stop tour';
    onRunningChange(true);
    Object.keys(state).forEach((k) => delete state[k]);
    last = performance.now();
    goStep(0);
    raf = requestAnimationFrame(frame);
  }

  function stop(resetCamera = true) {
    if (!running) return;
    running = false;
    cancelAnimationFrame(raf);
    card.hidden = true; sum.hidden = true;
    frameAboveCaption(false);
    onRunningChange(false);
    controls.enabled = true;
    ctx.setSim(saved.speed);
    ctx.showAvoidance(saved.avoidViz);
    if (saved.mode !== 'explore') { env.mapper.setMode(saved.mode); const m = $('mode'); if (m) m.value = saved.mode; }
    env.setFollow(saved.follow);
    btn.innerHTML = '&#9654; Demo tour';
    if (resetCamera && idx < steps.length - 1) env.cameraRig.reset();
  }

  const onAction = (ev) => {
    const a = ev.target.closest('[data-t]')?.dataset.t;
    if (!a) return;
    if (a === 'next') goStep(Math.min(idx + 1, steps.length - 1));
    else if (a === 'stop') stop();
    else if (a === 'report') onDownload();
    else if (a === 'kpi') onShowKpi();
    else if (a === 'replay') { stop(false); start(); }
  };
  card.addEventListener('click', onAction);
  sum.addEventListener('click', onAction);
  btn.addEventListener('click', () => (running ? stop() : start()));
  const onKey = (e) => { if (e.key === 'Escape' && running) stop(); };
  window.addEventListener('keydown', onKey);

  return {
    start, stop, isRunning: () => running, goto: (i) => { if (running) goStep(i); },
    dispose() { stop(); window.removeEventListener('keydown', onKey); btn.remove(); card.remove(); sum.remove(); },
  };
}
