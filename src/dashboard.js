// Dashboard shell controller: fills the header + KPI row, moves the JS-created panels into the side column and keeps the
// 3D canvas sized to its card. Reads only public simulation state (mapper.stats(), safety.state, fleet.agents); never writes sim state
// except through the same public calls the Controls panel already uses (mapper.setSimSpeed / mapper.reset / cameraRig.setView).
const $ = (id) => document.getElementById(id);
const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html !== undefined) e.innerHTML = html; return e; };

export function createDashboard() {
  const env = window.__env ?? window.__cave;
  const mapper = env?.mapper;
  if (!mapper) return null;
  const isCave = !!window.__cave && !window.__env;
  const actions = $('head-actions'), side = $('side');

  // Wheel scrolls the PAGE while the pointer merely hovers the 3D view; it zooms the camera once the view is clicked (or with Ctrl / Cmd).
  const stageEl = $('stage');
  if (stageEl) {
    let engaged = false;
    stageEl.addEventListener('pointerdown', () => { engaged = true; }, true);
    stageEl.addEventListener('pointerleave', () => { engaged = false; });
    stageEl.addEventListener('wheel', (e) => { if (!engaged && !e.ctrlKey && !e.metaKey) e.stopImmediatePropagation(); }, true);
  }

  // --- header actions: environment switch, existing buttons, run controls -----------------------------------------------------------
  for (const id of ['env-switch', 'controls-toggle', 'cave-controls-toggle', 'algo-btn', 'tour-btn']) { const n = $(id); if (n) actions.appendChild(n); }
  let speed = 1, paused = false;
  const speedSeg = el('div', 'seg'); speedSeg.setAttribute('role', 'group'); speedSeg.setAttribute('aria-label', 'Simulation speed');
  const pauseBtn = el('button', 'dbtn primary', 'Pause'), resetBtn = el('button', 'dbtn', 'Reset');
  const badge = $('run-badge');
  const apply = () => {
    mapper.setSimSpeed(paused ? 0 : speed);
    pauseBtn.textContent = paused ? 'Resume' : 'Pause';
    badge.className = `badge ${paused ? 'warn' : 'ok'}`; badge.querySelector('b').textContent = paused ? 'Paused' : 'Running';
    speedSeg.querySelectorAll('button').forEach((b) => b.classList.toggle('on', Number(b.dataset.s) === speed));
    const sel = $('simspeed') ?? $('cave-speed'); if (sel) sel.value = String(speed);
  };
  for (const s of [1, 2, 4]) { const b = el('button', '', `${s}×`); b.dataset.s = s; b.onclick = () => { speed = s; paused = false; apply(); }; speedSeg.appendChild(b); }
  pauseBtn.onclick = () => { paused = !paused; apply(); };
  resetBtn.onclick = () => { mapper.reset(); paused = false; apply(); };
  actions.append(speedSeg, pauseBtn, resetBtn);
  apply();

  // --- stage tools: camera presets ------------------------------------------------------------------------------------------------
  const tools = $('stage-tools');
  if (env.cameraRig) {
    const seg = el('div', 'seg');
    [['isometric', 'Overview'], ['top', 'Top-down'], ['robot', 'Robot view']].forEach(([v, label], i) => {
      const b = el('button', i === 0 ? 'on' : '', label);
      b.onclick = () => { env.cameraRig.setView(v); seg.querySelectorAll('button').forEach((x) => x.classList.toggle('on', x === b)); };
      seg.appendChild(b);
    });
    tools.appendChild(seg);
  } else $('stage-hint').textContent = 'Orbit: drag · Pan: right-drag · Zoom: click the view, then scroll (or Ctrl+scroll) · page scrolls otherwise';

  // --- cave: reuse its title text in the card header; its HUD buttons/panels become header buttons / side cards ------------------------
  const caveTitle = $('cave-title');
  if (caveTitle) { $('title').querySelector('h1').innerHTML = caveTitle.querySelector('h1')?.innerHTML ?? ''; $('title').querySelector('p').innerHTML = caveTitle.querySelector('p')?.innerHTML ?? ''; caveTitle.style.display = 'none'; }

  // --- side column ----------------------------------------------------------------------------------------------------------------
  for (const id of ['avoid-panel', 'kpi-panel', 'cave-slam-card', 'cave-map', 'details', 'controls', 'cave-controls']) { const n = $(id); if (n) side.appendChild(n); }
  for (const id of ['controls', 'cave-controls']) { const n = $(id); if (n) n.hidden = false; }

  // --- KPI row --------------------------------------------------------------------------------------------------------------------
  const row = $('kpi-row');
  const cards = ['cov', 'dist', 'c3', 'c4', 'time'].map(() => {
    const c = el('div', 'kpi', '<div class="ic idle">·</div><div><div class="v">-</div><div class="l"></div><div class="h"></div></div>');
    row.appendChild(c);
    return { ic: c.querySelector('.ic'), v: c.querySelector('.v'), l: c.querySelector('.l'), h: c.querySelector('.h') };
  });
  const set = (i, icon, tone, value, label, hint) => { const c = cards[i]; c.ic.className = `ic ${tone}`; c.ic.textContent = icon; c.v.textContent = value; c.l.textContent = label; c.h.textContent = hint; };
  const mmss = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
  let slamAt = 0, slamM = null;
  const refresh = () => {
    const st = mapper.stats();
    set(0, '◔', st.state === 'complete' ? 'ok' : 'info', `${(st.coverage * 100).toFixed(0)}%`, 'Map coverage', `State: ${st.state} · ${st.frontiers} frontiers`);
    set(1, '⇢', 'info', `${st.travelled.toFixed(0)} m`, 'Distance driven', `${(st.points / 1000).toFixed(1)}k map points`);
    const sf = mapper.safety?.state;
    if (sf) {
      const tone = { clear: 'ok', slow: 'warn', stop: 'fail' }[sf.level] ?? 'idle';
      set(2, '⛨', tone, sf.level.toUpperCase(), 'Safety layer', !sf.enabled ? 'disabled' : sf.threat ? `${sf.threat.track.id}: ${sf.threat.why}` : 'no predicted conflict');
      const movers = sf.tracks.filter((t) => t.state === 'moving').length;
      const agents = env.fleet?.agents?.length;
      set(3, '⚙', movers ? 'warn' : 'idle', agents ? `${movers} moving` : 'Static', agents ? 'Movers tracked' : 'Environment', agents ? `${agents} fleet agents · filter ${sf.filter ? 'on' : 'off'}` : 'no moving fleet');
    } else if (mapper.slam) {
      if (performance.now() - slamAt > 2000) { slamAt = performance.now(); slamM = mapper.slam.metrics(); }
      if (slamM) {
        set(2, '⌖', 'info', `${slamM.finalError.toFixed(2)} m`, 'SLAM position error', `odometry alone: ${slamM.finalErrorOdom.toFixed(2)} m`);
        set(3, '↺', slamM.loopClosures ? 'ok' : 'idle', String(slamM.loopClosures), 'Loop closures', `${slamM.keyframes} keyframes · ${slamM.rejectedLoops} rejected`);
      }
    }
    const t = mapper.simTime ?? 0, fps = (env.stats?.fps ?? env.stats?.()?.fps ?? 0);
    set(4, '◷', 'idle', mmss(t), 'Simulation time', `${Number(fps).toFixed(0)} fps · ${paused ? 'paused' : `${speed}× speed`}`);
    $('run-clock').textContent = mmss(t);
  };
  refresh();
  setInterval(refresh, 250);

  // --- keep the canvas sized to the card (window resize is not enough: panels open/close, layout reflows) -------------------------
  const app = $('app');
  let last = '';
  new ResizeObserver(() => { const k = `${app.clientWidth}x${app.clientHeight}`; if (k !== last) { last = k; window.dispatchEvent(new Event('resize')); } }).observe(app);
  return { refresh };
}
