// The live warehouse: AMRs, forklifts, people, dock trucks, sorter parcels and palletizing arms, driven in simulation time.
import * as THREE from 'three';
import { rosToThree } from '../../core/coords.js';
import { BELT_Z } from '../layout/dims.js';
import { createAgent } from './agent.js';
import { AMR_ROUTES, FORKLIFT_ROUTES, WALKER_ROUTES, STATION_WORKERS, SORTER_PATH, ARM_CELLS } from './routes.js';
import { buildForklift, buildAmr, loadedPallet, AMR } from '../models/vehicles.js';
import { buildWorker } from './Worker.js';
import { createArm } from './Arm.js';
import { createParcels } from './Parcels.js';
import { createTrucks } from './Trucks.js';

const STEP = 0.05;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

export function createWarehouseFleet({ materials: m, robotPose }) {
  const group = new THREE.Group();
  group.name = 'fleet';
  const movers = []; // { agent, sync(time) }
  const robotRef = { id: 'robot', x: 0, y: 0, radius: 0.75 };
  const setPose = (obj, s) => { obj.position.copy(rosToThree([s.x, s.y, 0])); obj.rotation.y = s.yaw; };

  // --- AMRs ---------------------------------------------------------------------------------------------
  for (const r of AMR_ROUTES) {
    const amr = buildAmr(m, { tint: r.tint });
    const agent = createAgent({
      id: r.id, wps: r.wps, speed: r.speed, turnRate: 3.0, stopDist: 2.8, cone: 1.0, radius: 0.6,
      hx: AMR.size[0] / 2, hy: AMR.size[1] / 2, height: AMR.size[2], hooks: { act: (wp) => { if (wp.tote !== undefined) amr.tote.visible = wp.tote; } },
    });
    group.add(amr.root);
    movers.push({ agent, tick: () => {}, sync: () => setPose(amr.root, agent.state) });
  }

  // --- Forklifts ----------------------------------------------------------------------------------------
  for (const r of FORKLIFT_ROUTES) {
    const fl = buildForklift(m, r.id);
    fl.carry.visible = !!r.initCarry;
    const slotMeshes = {};
    for (const sl of r.slots) {
      const p = loadedPallet(m, `${r.id}_${sl.name}`);
      p.position.copy(rosToThree([sl.x, sl.y, 0]));
      p.rotation.y = Math.PI / 2;
      p.visible = false;
      slotMeshes[sl.name] = p;
      group.add(p);
    }
    let lift = 0.2, target = 0.2;
    const at = () => Math.abs(lift - target) < 0.02;
    const agent = createAgent({
      id: r.id, wps: r.wps, speed: r.speed, turnRate: 1.5, stopDist: 3.8, cone: 0.9, radius: 1.3,
      hx: 1.5, hy: 0.55, height: 2.2,
      hooks: {
        prepare: (wp) => { target = wp.lift ?? 0.2; return at(); },
        act: (wp) => {
          if (wp.carry !== undefined) fl.carry.visible = wp.carry;
          wp.show?.forEach((n) => { slotMeshes[n].visible = true; });
          wp.hide?.forEach((n) => { slotMeshes[n].visible = false; });
        },
        finish: (wp) => { target = wp.liftAfter ?? 0.2; return at(); },
      },
    });
    group.add(fl.root);
    movers.push({
      agent,
      tick: (dt) => {
        lift += clamp(target - lift, -1.1 * dt, 1.1 * dt);
        fl.lift.position.y = lift;
        fl.mast2.position.y = Math.max(0, lift - 1.3) * 0.9;
        const spin = (agent.state.v * agent.state.dir * dt) / 0.25;
        fl.wheels.forEach((w) => w.rotateY(spin));
      },
      sync: () => setPose(fl.root, agent.state),
    });
  }

  // --- People -------------------------------------------------------------------------------------------
  const workers = [];
  for (const r of WALKER_ROUTES) {
    const w = buildWorker(m);
    const agent = createAgent({
      id: r.id, wps: r.wps, speed: r.speed, turnRate: 3.5, stopDist: 2.2, cone: 0.9, radius: 0.45,
      hx: 0.27, hy: 0.27, height: 1.8, cat: 'person',
    });
    group.add(w.root);
    movers.push({ agent, tick: () => {}, sync: (time) => { setPose(w.root, agent.state); w.animate(time, agent.state.v, false); } });
    workers.push(w);
  }
  const stationColliders = STATION_WORKERS.map(([x, y, yaw], i) => {
    const w = buildWorker(m, 'hiVis');
    setPose(w.root, { x, y, yaw });
    group.add(w.root);
    workers.push(w);
    return { w, collider: { t: 'b', cx: x, cy: y, hx: 0.27, hy: 0.27, c: 1, s: 0, z0: 0, z1: 1.8, x0: x - 0.27, x1: x + 0.27, y0: y - 0.27, y1: y + 0.27, cat: 'person', id: `station_worker_${i}`, dyn: true } };
  });

  // --- Cargo flow + robots + trucks --------------------------------------------------------------------
  const parcels = createParcels(m, SORTER_PATH, BELT_Z - 0.2, 26);
  group.add(parcels.mesh);
  const arms = ARM_CELLS.map((c) => createArm(m, c));
  arms.forEach((a) => group.add(a.root));
  const trucks = createTrucks(m);
  trucks.group.forEach((t) => group.add(t));

  group.traverse((o) => { if (o.isMesh && !o.userData.category) o.userData.category = 'vehicle'; o.castShadow = o.isMesh; });

  let clock = 0;
  const entries = movers.map((mv) => ({ id: mv.agent.id, state: mv.agent.state, radius: mv.agent.radius }));
  function step(dt) {
    clock += dt;
    robotRef.x = robotPose.x; robotRef.y = robotPose.y;
    const others = [robotRef, ...entries.map((e) => ({ id: e.id, x: e.state.x, y: e.state.y, radius: e.radius }))];
    for (const mv of movers) { mv.agent.update(dt, others); mv.tick(dt); }
    parcels.update(dt);
    arms.forEach((a) => a.update(dt));
    trucks.update(clock);
  }

  function update(simDt) {
    let remaining = Math.min(simDt, 1.0);
    while (remaining > 1e-6) { const h = Math.min(STEP, remaining); step(h); remaining -= h; }
    for (const mv of movers) mv.sync(clock);
    stationColliders.forEach(({ w }) => w.animate(clock, 0, true));
  }
  update(0);

  const colliders = [...movers.map((mv) => mv.agent.collider), ...stationColliders.map((s) => s.collider)];
  const dispose = () => { parcels.dispose(); arms.forEach((a) => a.dispose()); trucks.dispose(); group.traverse((o) => { if (o.isMesh && !o.isInstancedMesh) o.geometry.dispose(); }); };
  return { group, update, colliders, dispose, agents: movers.map((mv) => mv.agent) };
}
