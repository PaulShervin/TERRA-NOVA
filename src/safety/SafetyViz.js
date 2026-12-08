// Visualises the avoidance logic: velocity arrows (x 3 s), predicted paths, safety zones, predicted collision point,
// per-object labels and an explanatory HUD panel. Purely a view of mapper.safety.state - it never changes behaviour.
import './safety.css';
import * as THREE from 'three';

const POOL = 10;
const lab = { person: 'Person', vehicle: 'Vehicle' };
const nameOf = (id, cat) => `${lab[cat] ?? cat}${id.startsWith('fork') ? ' (forklift)' : id.startsWith('amr') ? ' (AMR)' : ''}`;
const ros = (x, y, z) => new THREE.Vector3(x, z, -y);

export function createSafetyViz(env) {
  const safety = env.mapper.safety;
  const cfg = safety.config;
  const group = new THREE.Group();
  group.name = 'safety_viz';
  env.scene.add(group);
  let visible = true;

  const flat = (inner, outer, color, op) => {
    const m = new THREE.Mesh(new THREE.RingGeometry(inner, outer, 64).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: op, depthWrite: false, side: THREE.DoubleSide }));
    m.renderOrder = 5; return m;
  };
  const slowRing = flat(cfg.slowR - 0.06, cfg.slowR, '#ffb020', 0.35);
  const stopRing = flat(cfg.stopR - 0.06, cfg.stopR, '#ff4d4d', 0.5);
  const slowFill = flat(cfg.stopR, cfg.slowR, '#ffb020', 0.06);
  group.add(slowRing, stopRing, slowFill);
  const pathGeo = () => new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
  const robotPath = new THREE.Line(pathGeo(), new THREE.LineBasicMaterial({ color: '#3ddc84', depthTest: false }));
  robotPath.renderOrder = 6; group.add(robotPath);
  const hit = new THREE.Mesh(new THREE.SphereGeometry(0.35, 16, 12), new THREE.MeshBasicMaterial({ color: '#ff3030', transparent: true, opacity: 0.85, depthTest: false }));
  hit.renderOrder = 7; hit.visible = false; group.add(hit);

  const labels = document.createElement('div');
  (document.getElementById('stage') ?? document.body).appendChild(labels); // labels are positioned inside the dashboard's 3D card
  const pool = Array.from({ length: POOL }, () => {
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, '#ff9f1c', 0.5, 0.35);
    arrow.line.material.depthTest = false; arrow.cone.material.depthTest = false; arrow.line.renderOrder = arrow.cone.renderOrder = 6;
    const ring = flat(0.9, 1.0, '#ff9f1c', 0.8);
    const path = new THREE.Line(pathGeo(), new THREE.LineDashedMaterial({ color: '#ff9f1c', dashSize: 0.3, gapSize: 0.2, depthTest: false }));
    path.renderOrder = 6;
    const el = document.createElement('div');
    el.className = 'dyn-label';
    labels.appendChild(el);
    group.add(arrow, ring, path);
    return { arrow, ring, path, el };
  });

  const panel = document.createElement('aside');
  panel.id = 'avoid-panel';
  panel.className = 'panel';
  document.body.appendChild(panel);

  const set2 = (line, a, b) => { line.geometry.setFromPoints([a, b]); line.computeLineDistances?.(); };
  let raf = 0, t0 = performance.now();

  function frame() {
    raf = requestAnimationFrame(frame);
    const S = safety.state, p = env.driver.pose;
    group.visible = visible;
    panel.style.display = visible ? '' : 'none';
    labels.style.display = visible ? '' : 'none';
    if (!visible) return;
    const pulse = 0.5 + 0.5 * Math.sin((performance.now() - t0) / 120);
    for (const r of [slowRing, stopRing, slowFill]) r.position.copy(ros(p.x, p.y, 0.05));
    stopRing.material.opacity = S.level === 'stop' ? 0.5 + 0.4 * pulse : 0.45;
    slowRing.material.opacity = S.level === 'slow' ? 0.6 : 0.3;
    const v = Math.max(p.v ?? 0, cfg.nominalV);
    const head = ros(p.x + Math.cos(p.yaw) * v * cfg.horizon, p.y + Math.sin(p.yaw) * v * cfg.horizon, 0.1);
    set2(robotPath, ros(p.x, p.y, 0.1), head);

    const near = [...S.tracks].filter((t) => t.dist != null && t.dist < 14).sort((a, b) => a.dist - b.dist).slice(0, POOL);
    const stageEl = labels.parentElement, W = stageEl.clientWidth, H = stageEl.clientHeight;
    pool.forEach((slot, i) => {
      const tr = near[i];
      const on = !!tr;
      slot.arrow.visible = slot.ring.visible = slot.path.visible = on;
      slot.el.style.display = on ? '' : 'none';
      if (!on) return;
      const isThreat = S.threat?.track === tr && S.level !== 'clear';
      const col = isThreat ? '#ff4d4d' : tr.state === 'static' ? '#4cc9f0' : '#ff9f1c';
      slot.ring.material.color.set(col); slot.ring.position.copy(ros(tr.x, tr.y, 0.06)); slot.ring.scale.setScalar(tr.r + 0.35);
      const moving = tr.state === 'moving';
      slot.arrow.visible = slot.path.visible = moving;
      if (moving) {
        const len = Math.max(0.8, tr.speed * cfg.horizon);
        slot.arrow.position.copy(ros(tr.x, tr.y, 1.0));
        slot.arrow.setDirection(new THREE.Vector3(tr.vx, 0, -tr.vy).normalize());
        slot.arrow.setLength(len, 0.6, 0.4);
        slot.arrow.setColor(col);
        slot.path.material.color.set(col);
        set2(slot.path, ros(tr.x, tr.y, 0.12), ros(tr.x + tr.vx * cfg.horizon, tr.y + tr.vy * cfg.horizon, 0.12));
      }
      const v3 = ros(tr.x, tr.y, 2.1).project(env.camera);
      const stripH = document.getElementById('inset-bg')?.offsetHeight ?? 0;
      const show = v3.z < 1 && Math.abs(v3.x) < 1.1 && Math.abs(v3.y) < 1.1 && (-v3.y * 0.5 + 0.5) * H > stripH + 24;
      slot.el.style.display = show ? '' : 'none';
      slot.el.style.left = `${(v3.x * 0.5 + 0.5) * W}px`;
      slot.el.style.top = `${(-v3.y * 0.5 + 0.5) * H}px`;
      slot.el.className = `dyn-label ${isThreat ? 'threat' : tr.state === 'static' ? 'static' : ''}`;
      const stateTxt = moving ? `moving ${tr.speed.toFixed(1)} m/s &rarr; <u>excluded from map</u>`
        : tr.state === 'static' ? 'stopped &rarr; <u>now a map obstacle</u>' : 'new &rarr; held out of map';
      slot.el.innerHTML = `${nameOf(tr.id, tr.cat)}<br><span style="font-weight:500">${stateTxt}${isThreat && S.threat.tMin != null ? ` &middot; TTC ${S.threat.tMin.toFixed(1)} s` : ''}</span>`;
    });

    const th = S.threat;
    hit.visible = !!th && S.level !== 'clear' && th.tMin != null;
    if (hit.visible) {
      hit.position.copy(ros(p.x + Math.cos(p.yaw) * v * th.tMin, p.y + Math.sin(p.yaw) * v * th.tMin, 0.6));
      hit.scale.setScalar(0.8 + 0.5 * pulse);
    }

    const moving = S.tracks.filter((t) => t.state === 'moving').length;
    const still = S.tracks.filter((t) => t.state === 'static').length;
    const reason = th ? `${nameOf(th.track.id, th.track.cat)} &ndash; ${th.why}${th.tMin ? ` (TTC ${th.tMin.toFixed(1)} s)` : ''}` : 'no predicted conflict';
    const act = S.level === 'stop' ? 'robot HOLDS, re-plans when clear' : S.level === 'slow' ? `speed limited to ${Math.round(S.scale * 100)} %` : 'full speed';
    panel.innerHTML = `<h3>Dynamic-obstacle avoidance <span class="pill ${S.level}">${S.level.toUpperCase()}</span></h3>
      <div>${reason} &middot; ${act}</div>
      <div class="row"><b>Map layer</b><span>${moving} mover${moving === 1 ? '' : 's'} (&gt;${cfg.movingV} m/s) kept <u>out</u> of the static map &middot; ${still} stopped object${still === 1 ? '' : 's'} (&gt;${cfg.confirmAge} s) added as obstacles</span></div>
      <div class="row"><b>Safety layer</b><span>every track predicted <b style="min-width:0">${cfg.horizon} s</b> ahead; TTC &lt; ${cfg.horizon} s &rarr; slow, &lt; ${cfg.stopTtc} s or &lt; ${cfg.stopR} m &rarr; stop</span></div>
      <small><i style="background:#ff9f1c"></i>arrow = velocity &times; ${cfg.horizon} s &nbsp;<i style="background:#ff3030"></i>predicted collision &nbsp;<i style="background:#4cc9f0"></i>stationary &nbsp;<i style="background:#ffb020"></i>${cfg.slowR} m warning &nbsp;<i style="background:#ff4d4d"></i>${cfg.stopR} m stop</small>`;
  }
  frame();

  return {
    setVisible: (on) => { visible = on; },
    dispose: () => { cancelAnimationFrame(raf); env.scene.remove(group); labels.remove(); panel.remove(); },
  };
}
