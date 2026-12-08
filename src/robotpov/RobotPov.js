// Robot point of view: the main 3D view becomes the robot's own camera, with everything the robot perceives drawn on top:
//   - the latest LiDAR returns (dots coloured by class), - detected objects (box + class + range), - tracked movers (arrow = velocity,
//   "excluded from map" / TTC), - the planned path and frontier goal, plus a "what the robot sees" panel (class mix, nearest obstacle,
//   safety decision, explorer state). Pure view: reads mapper / safety state, never changes the simulation.
import './pov.css';
import * as THREE from 'three';
import { CATEGORY_COLORS } from '../core/materials.js';
import { SENSOR_FRAMES, ROBOT_SCALE } from '../Robot.js';
import { rosToThree } from '../core/coords.js';

const NAMES = { rack: 'Rack', storage: 'Cargo / pallet', machinery: 'Machine', equipment: 'Equipment', container: 'Container', fence: 'Fence', barrier: 'Barrier',
  pipe: 'Pipe', platform: 'Platform', obstacle: 'Obstacle', dock: 'Dock', office: 'Office', person: 'Person', vehicle: 'Vehicle', pillar: 'Pillar', wall: 'Wall', floor: 'Floor' };
const BOX_SKIP = new Set(['floor', 'wall', 'pathway', 'pillar', 'pipe']);
const PRETTY_ID = (id) => (id.startsWith('fork') ? 'Forklift' : id.startsWith('amr') ? 'AMR' : id.startsWith('walker') || id.startsWith('station') ? 'Worker' : null);
const POV_FOV = 78;

export function createRobotPov(env) {
  const stage = document.getElementById('stage') ?? document.getElementById('app')?.parentElement;
  const app = document.getElementById('app');
  const mapper = env.mapper, safety = mapper.safety, cam = env.camera, rig = env.cameraRig;
  const canvas = document.createElement('canvas'); canvas.id = 'pov-canvas';
  const panel = document.createElement('div'); panel.id = 'pov-panel';
  const legend = document.createElement('div'); legend.id = 'pov-legend';
  legend.innerHTML = ['wall', 'rack', 'storage', 'person', 'vehicle', 'machinery'].map((c) => `<i style="background:${CATEGORY_COLORS[c]}"></i>${NAMES[c]}`).join('') +
    '<i style="background:#ff9f1c"></i>mover<i style="background:#3ddc84"></i>planned path';
  stage.append(canvas, panel, legend);
  const ctx = canvas.getContext('2d');

  let on = false, raf = 0, panelTimer = 0;
  let saved = null;
  const items = new Map();
  const refreshItems = () => { items.clear(); for (const it of mapper.world.items) items.set(it.id, it); };
  const v = new THREE.Vector3();
  const project = (x, y, z, w, h) => {
    v.set(x, z, -y).project(cam);
    return v.z > 1 || v.z < -1 ? null : [(v.x * 0.5 + 0.5) * w, (-v.y * 0.5 + 0.5) * h, v.z];
  };

  function setCamera() {
    const robot = env.robot.root;
    robot.updateMatrixWorld(true);
    const p = rosToThree(SENSOR_FRAMES.camera_link).add(new THREE.Vector3(0.02, 0, 0));
    cam.position.copy(robot.localToWorld(p.clone()));
    const ahead = robot.localToWorld(p.clone().add(new THREE.Vector3(6, -0.2, 0)));
    cam.lookAt(ahead);
    rig.controls.target.copy(ahead);
    cam.updateMatrixWorld(true);
  }

  function enter() {
    if (on) return;
    on = true;
    saved = { pos: cam.position.clone(), target: rig.controls.target.clone(), fov: cam.fov, minD: rig.controls.minDistance, damping: rig.controls.enableDamping, enabled: rig.controls.enabled, robotVisible: env.robot.root.visible, layer1: cam.layers.isEnabled(1), mapVis: mapper.cloud.mainPoints.visible };
    env.setMapVisible?.(false); // the accumulated map cloud would swamp the first-person view; the live returns are drawn instead
    rig.controls.enabled = false; rig.controls.minDistance = 0.05; rig.controls.enableDamping = false;
    cam.fov = POV_FOV; cam.layers.enable(1); // roof (layer 1) visible like the real RGB camera
    env.robot.root.visible = false;
    env.setFollow?.(false);
    { const r = app.getBoundingClientRect(); rig.resize(r.width, r.height); cam.updateProjectionMatrix(); }
    document.body.classList.add('pov-active');
    for (const e of [canvas, panel, legend]) e.style.display = 'block';
    btn?.classList.add('pov-on'); if (btn) btn.textContent = 'Exit robot POV';
    refreshItems();
    loop();
  }

  function exit() {
    if (!on) return;
    on = false; cancelAnimationFrame(raf);
    cam.fov = saved.fov; cam.position.copy(saved.pos); rig.controls.target.copy(saved.target);
    rig.controls.minDistance = saved.minD; rig.controls.enableDamping = saved.damping; rig.controls.enabled = saved.enabled;
    if (!saved.layer1) cam.layers.disable(1);
    env.robot.root.visible = saved.robotVisible;
    env.setMapVisible?.(saved.mapVis);
    const r = app.getBoundingClientRect(); rig.resize(r.width, r.height); // restores the view offset
    cam.updateProjectionMatrix(); rig.controls.update();
    document.body.classList.remove('pov-active');
    for (const e of [canvas, panel, legend]) e.style.display = 'none';
    btn?.classList.remove('pov-on'); if (btn) btn.textContent = 'Robot POV';
  }

  const rect = () => canvas.getBoundingClientRect();
  function sizeCanvas() {
    const r = rect(), dpr = Math.min(window.devicePixelRatio, 2);
    if (canvas.width !== Math.round(r.width * dpr)) { canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return [r.width, r.height];
  }

  function label(text, x, y, color, filled = true) {
    ctx.font = '600 11.5px "Segoe UI", sans-serif';
    const tw = ctx.measureText(text).width + 10;
    if (filled) { ctx.fillStyle = 'rgba(8,16,32,.86)'; ctx.fillRect(x, y - 15, tw, 17); }
    ctx.strokeStyle = color; ctx.lineWidth = 1; if (filled) ctx.strokeRect(x, y - 15, tw, 17);
    ctx.fillStyle = '#fff'; ctx.fillText(text, x + 5, y - 2);
  }

  function boxOf(it) { // 8 corners (ROS) of a collider
    const z0 = it.z0, z1 = it.z1, out = [];
    if (it.t === 'b') {
      for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
        const lx = sx * it.hx, ly = sy * it.hy;
        const x = it.cx + it.c * lx - it.s * ly, y = it.cy + it.s * lx + it.c * ly;
        out.push([x, y, z0], [x, y, z1]);
      }
    } else for (const a of [0, 1.57, 3.14, 4.71]) { const x = it.cx + Math.cos(a) * it.r, y = it.cy + Math.sin(a) * it.r; out.push([x, y, z0], [x, y, z1]); }
    return out;
  }

  function drawBox(it, w, h, color, text, lw = 1.6) {
    let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, ok = 0;
    for (const [x, y, z] of boxOf(it)) {
      const p = project(x, y, z, w, h);
      if (!p) continue;
      ok++; x0 = Math.min(x0, p[0]); x1 = Math.max(x1, p[0]); y0 = Math.min(y0, p[1]); y1 = Math.max(y1, p[1]);
    }
    if (ok < 4 || x1 < 0 || x0 > w || y1 < 0 || y0 > h || x1 - x0 > w * 1.2) return null;
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
    if (text) label(text, Math.max(2, x0), Math.max(18, y0), color);
    return [x0, y0, x1, y1];
  }

  function frame(dt) {
    setCamera();
    const [w, h] = sizeCanvas();
    ctx.clearRect(0, 0, w, h);
    const stripH = document.getElementById('inset-bg')?.offsetHeight ?? 0;
    ctx.save(); ctx.beginPath(); ctx.rect(0, stripH, w, h - stripH); ctx.clip(); // never draw over the sensor-view strip
    const scanData = mapper.lastScan, S = safety.state;
    if (!scanData) { ctx.restore(); return; }
    const { rays, pose } = scanData;

    // 1) LiDAR returns: every hit of the last sweep, coloured by class (nearer = brighter)
    for (let i = 0; i < rays.length; i += 2) {
      const r = rays[i];
      if (!r.hit) continue;
      const X = pose.x + r.dx * r.range, Y = pose.y + r.dy * r.range, Z = pose.z + r.dz * r.range;
      const p = project(X, Y, Z, w, h);
      if (!p || p[0] < 0 || p[0] > w || p[1] < 0 || p[1] > h) continue;
      ctx.globalAlpha = Math.max(0.25, 1 - r.range / 22);
      ctx.fillStyle = CATEGORY_COLORS[r.cat] ?? '#9aa';
      ctx.fillRect(p[0] - 1, p[1] - 1, 2.4, 2.4);
    }
    ctx.globalAlpha = 1;

    // 2) planned path + frontier goal
    const path = mapper.explorer?.getPath?.() ?? [];
    ctx.strokeStyle = '#3ddc84'; ctx.lineWidth = 3; ctx.setLineDash([9, 6]); ctx.beginPath();
    let started = false;
    for (const pt of path) {
      const p = project(pt[0], pt[1], 0.06, w, h);
      if (!p) { started = false; continue; }
      if (!started) { ctx.moveTo(p[0], p[1]); started = true; } else ctx.lineTo(p[0], p[1]);
    }
    ctx.stroke(); ctx.setLineDash([]);
    const goal = mapper.explorer?.getGoal?.();
    if (goal) {
      const p = project(goal[0], goal[1], 0.1, w, h);
      if (p) { ctx.fillStyle = '#3ddc84'; ctx.beginPath(); ctx.arc(p[0], p[1], 7, 0, 7); ctx.fill(); label(`frontier goal · ${Math.hypot(goal[0] - pose.x, goal[1] - pose.y).toFixed(1)} m`, p[0] + 10, p[1] - 4, '#3ddc84'); }
    }

    // 3) detected objects (ids seen in the last sweep) - nearest first
    const seen = new Map();
    for (const r of rays) if (r.hit && r.id != null) seen.set(r.id, (seen.get(r.id) ?? 0) + 1);
    if (items.size !== mapper.world.items.length) refreshItems();
    const list = [];
    for (const [id, n] of seen) {
      const it = items.get(id);
      if (!it || n < 3 || BOX_SKIP.has(it.cat) || it.dyn) continue;
      list.push({ it, d: Math.hypot(it.cx - pose.x, it.cy - pose.y), id });
    }
    list.sort((a, b) => a.d - b.d);
    for (const { it, d } of list.slice(0, 9)) drawBox(it, w, h, CATEGORY_COLORS[it.cat] ?? '#ccc', `${NAMES[it.cat] ?? it.cat} · ${d.toFixed(1)} m`, 1.4);

    // 4) tracked movers: box + velocity arrow + map / safety decision
    for (const tr of S.tracks) {
      const it = items.get(tr.id);
      if (!it) continue;
      const d = Math.hypot(tr.x - pose.x, tr.y - pose.y);
      if (d > 20) continue;
      const threat = S.threat?.track === tr && S.level !== 'clear';
      const col = threat ? '#ff4d4d' : tr.state === 'static' ? '#4cc9f0' : '#ff9f1c';
      const nm = PRETTY_ID(tr.id) ?? NAMES[tr.cat];
      const st = tr.state === 'moving' ? `${tr.speed.toFixed(1)} m/s · excluded from map` : tr.state === 'static' ? 'stopped · in map' : 'new';
      const bb = drawBox(it, w, h, col, `${nm} · ${d.toFixed(1)} m · ${st}${threat && S.threat.tMin != null ? ` · TTC ${S.threat.tMin.toFixed(1)} s` : ''}`, threat ? 3 : 2.2);
      if (bb && tr.state === 'moving') {
        const a = project(tr.x, tr.y, 1.0, w, h), b = project(tr.x + tr.vx * 3, tr.y + tr.vy * 3, 1.0, w, h);
        if (a && b) {
          ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
          const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
          ctx.beginPath(); ctx.moveTo(b[0], b[1]); ctx.lineTo(b[0] - 11 * Math.cos(ang - 0.45), b[1] - 11 * Math.sin(ang - 0.45)); ctx.lineTo(b[0] - 11 * Math.cos(ang + 0.45), b[1] - 11 * Math.sin(ang + 0.45)); ctx.fill();
        }
      }
    }

    // 5) crosshair + stop banner
    ctx.strokeStyle = 'rgba(255,255,255,.55)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(w / 2 - 14, h / 2); ctx.lineTo(w / 2 + 14, h / 2); ctx.moveTo(w / 2, h / 2 - 14); ctx.lineTo(w / 2, h / 2 + 14); ctx.stroke();
    if (S.level !== 'clear') {
      ctx.fillStyle = S.level === 'stop' ? 'rgba(224,56,46,.9)' : 'rgba(255,176,32,.92)';
      ctx.fillRect(w / 2 - 150, h - 52, 300, 30);
      ctx.fillStyle = S.level === 'stop' ? '#fff' : '#1a1200'; ctx.font = '700 14px "Segoe UI", sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(S.level === 'stop' ? 'STOP – robot holds' : `SLOW – ${Math.round(S.scale * 100)} % speed`, w / 2, h - 32); ctx.textAlign = 'left';
    }
    ctx.restore();
    panelTimer -= dt;
    if (panelTimer <= 0) { panelTimer = 0.25; updatePanel(scanData); }
  }

  function updatePanel({ rays, pose }) {
    const S = safety.state, st = mapper.stats();
    const cnt = {}; let hits = 0, nearest = Infinity;
    for (const r of rays) {
      if (!r.hit) continue;
      hits++; cnt[r.cat] = (cnt[r.cat] ?? 0) + 1;
      const az = Math.atan2(r.dy, r.dx) - pose.yaw, rel = Math.atan2(Math.sin(az), Math.cos(az));
      const z = pose.z + r.dz * r.range;
      if (r.cat !== 'floor' && Math.abs(rel) < 0.6 && z > 0.1 && z < 1.5) nearest = Math.min(nearest, r.range * Math.hypot(r.dx, r.dy));
    }
    const top = Object.entries(cnt).sort((a, b) => b[1] - a[1]).slice(0, 6);
    const bars = top.map(([c, n]) => `<div class="bar"><i style="background:${CATEGORY_COLORS[c] ?? '#999'}"></i><span class="n">${NAMES[c] ?? c}</span><span class="t"><u style="width:${(100 * n / hits).toFixed(0)}%;background:${CATEGORY_COLORS[c] ?? '#999'}"></u></span>${(100 * n / hits).toFixed(0)}%</div>`).join('');
    const mov = S.tracks.filter((t) => t.state === 'moving').length, still = S.tracks.filter((t) => t.state === 'static').length;
    const th = S.threat ? `${PRETTY_ID(S.threat.track.id) ?? NAMES[S.threat.track.cat]} – ${S.threat.why}` : 'no predicted conflict';
    panel.innerHTML = `<h4>Robot point of view <em>LIVE</em></h4>
      <div>RGB camera ${POV_FOV}&deg; &middot; 16-beam 3D LiDAR 360&deg; &middot; 5 Hz</div>
      <div class="sec"><b>LiDAR sweep: ${rays.length} rays &rarr; ${hits} returns</b>${bars}</div>
      <div class="sec"><b>Perception</b>Nearest obstacle ahead: <b style="display:inline;color:#fff">${Number.isFinite(nearest) ? nearest.toFixed(1) + ' m' : 'clear (&gt; 25 m)'}</b><br>
        ${mov} mover${mov === 1 ? '' : 's'} tracked (kept out of map) &middot; ${still} stopped object${still === 1 ? '' : 's'} (in map)</div>
      <div class="sec"><b>Decision</b><span class="lvl ${S.level}">${S.level.toUpperCase()}</span> ${th}<br>
        Explorer: ${st.state} &middot; ${st.frontiers ?? 0} frontiers &middot; speed ${(env.driver.pose.v ?? 0).toFixed(1)} m/s</div>
      <div class="sec"><b>Map</b>${st.points.toLocaleString()} points &middot; ${(st.coverage * 100).toFixed(0)} % explored &middot; ${st.travelled.toFixed(0)} m driven</div>`;
  }

  let last = performance.now();
  function loop() {
    raf = requestAnimationFrame(loop);
    const now = performance.now(), dt = Math.min(0.1, (now - last) / 1000); last = now;
    frame(dt);
  }

  // --- toggle button + hotkey ---------------------------------------------------------------------------------------------------------
  let btn = null;
  const toggle = () => (on ? exit() : enter());
  const attach = () => {
    const tools = document.getElementById('stage-tools');
    if (!tools) { requestAnimationFrame(attach); return; }
    btn = document.createElement('button'); btn.id = 'pov-btn'; btn.className = 'dbtn'; btn.textContent = 'Robot POV'; btn.title = 'See what the robot sees (P)';
    btn.onclick = toggle; tools.appendChild(btn);
  };
  attach();
  window.addEventListener('keydown', (e) => { if ((e.key === 'p' || e.key === 'P') && !/INPUT|SELECT|TEXTAREA/.test(document.activeElement?.tagName)) toggle(); if (e.key === 'Escape' && on) exit(); });
  return { enter, exit, toggle, isOn: () => on, dispose: () => { exit(); canvas.remove(); panel.remove(); legend.remove(); } };
}
