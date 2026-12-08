// Observation-only KPI tracker for the warehouse. It never touches fleet/ or safety/ source: it wraps the PUBLIC
// fleet.update() / safety.observe() entry points (call-through, same arguments) and reads public state afterwards.
//
//  Observable and counted:
//   - forklift pallets moved   : an agent whose `waypoint` advances past a stop with carry === false (pallet set down)
//   - AMR totes delivered      : an AMR waypoint advancing past a stop with tote === false (tote unloaded)
//   - parcels through sort gate: instance positions of the 'sorter_parcels' InstancedMesh crossing y = 0 on the east leg
//   - cartons palletized       : carton meshes (children of arm_* roots) turning visible; pallets built = stack resets
//   - dock arrivals / trucks docked: 'truck' roots reaching the dock bumper line
//   - fleet utilisation        : sim-time share of AMRs + forklifts that are driving or handling load (not waiting)
//   - safety events            : debounced slow/stop episodes from safety.state.level, sampled on every LiDAR scan
import { TRUCK_DOCK_Y } from '../fleet/routes.js';

const GATE = { x: 27, y: 0, tol: 0.6 };
const MAX_EVENTS = 500;
const EPISODE_GAP = 1.5; // s of continuous 'clear' that closes a safety episode
const isVehicle = (a) => a.id.startsWith('amr') || a.id.startsWith('fork');

export function createKpiTracker(env) {
  const { mapper, fleet } = env;
  const safety = mapper.safety;
  const t0 = mapper.simTime;
  const counts = { pallets: 0, totes: 0, parcels: 0, cartons: 0, palletsBuilt: 0, dockArrivals: 0 };
  const perAgent = {};
  const prevWp = new Map();
  const fleetTime = { driving: 0, handling: 0, waiting: 0 };
  const events = []; // closed safety episodes
  const transitions = []; // raw level changes
  const safe = { slowEvents: 0, stopEvents: 0, encounters: 0, timeIn: { clear: 0, slow: 0, stop: 0 }, level: 'clear', lastT: null, open: null };

  // --- scene lookups (fleet.group children) ------------------------------------------------------------
  const group = fleet?.group;
  const parcelMesh = group?.getObjectByName('sorter_parcels') ?? null;
  const parcelPrev = parcelMesh ? new Float32Array(parcelMesh.count).fill(NaN) : null;
  const armRoots = (group?.children ?? []).filter((o) => o.name?.startsWith('arm_'));
  const armSlots = armRoots.map((root) => {
    const meshes = root.children.filter((o) => o.isMesh && !String(o.name).endsWith('_pallet') && o.geometry?.type === 'BoxGeometry');
    return meshes.length === 13 ? meshes.slice(0, 12) : null; // 12 carton slots + the feed-conveyor carton (last)
  });
  const armOk = armRoots.length > 0 && armSlots.every(Boolean);
  const armPrev = armRoots.map(() => 0);
  const trucks = (group?.children ?? []).filter((o) => o.name === 'truck');
  const truckPrev = trucks.map(() => null);
  const truckDocked = (tr) => tr.visible && Math.abs(-tr.position.z - TRUCK_DOCK_Y) < 0.5;

  const bump = (id, key) => { (perAgent[id] ??= { pallets: 0, totes: 0 })[key] += 1; };

  function sampleAgents(dt) {
    let n = 0;
    for (const a of fleet.agents) {
      if (!isVehicle(a)) continue;
      n += 1;
      const wp = a.waypoint, prev = prevWp.get(a.id);
      if (prev !== undefined && prev !== wp) {
        if (a.id.startsWith('fork') && prev.carry === false) { counts.pallets += 1; bump(a.id, 'pallets'); }
        if (a.id.startsWith('amr') && prev.tote === false) { counts.totes += 1; bump(a.id, 'totes'); }
      }
      prevWp.set(a.id, wp);
      if (a.mode !== 'move') fleetTime.handling += dt;
      else if (a.state.v > 0.05) fleetTime.driving += dt;
      else fleetTime.waiting += dt;
    }
    return n;
  }

  function sampleParcels() {
    if (!parcelMesh) return;
    const a = parcelMesh.instanceMatrix.array;
    for (let i = 0; i < parcelPrev.length; i++) {
      const x = a[i * 16 + 12], y = -a[i * 16 + 14]; // three (x, z) -> ROS (x, -z)
      const py = parcelPrev[i];
      if (!Number.isNaN(py) && py < GATE.y && y >= GATE.y && Math.abs(x - GATE.x) < GATE.tol) counts.parcels += 1;
      parcelPrev[i] = y;
    }
  }

  function sampleArms() {
    if (!armOk) return;
    armSlots.forEach((slots, i) => {
      const placed = slots.reduce((s, m) => s + (m.visible ? 1 : 0), 0);
      if (placed > armPrev[i]) counts.cartons += placed - armPrev[i];
      else if (placed < armPrev[i] && armPrev[i] >= slots.length) counts.palletsBuilt += 1;
      armPrev[i] = placed;
    });
  }

  function sampleTrucks() {
    trucks.forEach((tr, i) => {
      const d = truckDocked(tr);
      if (truckPrev[i] === false && d) counts.dockArrivals += 1;
      truckPrev[i] = d;
    });
  }

  const origUpdate = fleet?.update;
  if (fleet) {
    fleet.update = (simDt, ...rest) => {
      const r = origUpdate(simDt, ...rest);
      const dt = Math.min(Math.max(simDt, 0), 1);
      if (dt > 0 || prevWp.size === 0) { sampleAgents(dt); sampleParcels(); sampleArms(); sampleTrucks(); }
      return r;
    };
  }

  // --- safety: sampled on every LiDAR scan so slow/stop episodes are not missed at high sim speed -------------
  // The raw level chatters (slow -> clear -> slow every scan near a mover), so counted "events" are debounced
  // episodes: an episode ends only after the level has been clear for EPISODE_GAP seconds of sim time.
  // slowEvents = episodes that peaked at slow, stopEvents = episodes that peaked at stop (an escalation moves it).
  const origObserve = safety.observe;
  safety.observe = (time, hits, pose, lookup) => {
    const r = origObserve(time, hits, pose, lookup);
    const S = safety.state;
    const dt = safe.lastT == null ? 0 : Math.max(0, Math.min(time - safe.lastT, 1));
    safe.timeIn[safe.level] += dt;
    safe.lastT = time;
    if (S.level !== safe.level) logTransition(time, S, pose);
    trackEpisode(time, S, pose);
    return r;
  };

  function logTransition(time, S, pose) {
    const th = S.threat;
    transitions.push({
      simTime: +time.toFixed(2), from: safe.level, to: S.level, object: th?.track.id ?? null, reason: th?.why ?? null,
      ttc: th?.tMin != null ? +th.tMin.toFixed(2) : null, robot: { x: +pose.x.toFixed(2), y: +pose.y.toFixed(2) },
    });
    if (transitions.length > MAX_EVENTS) transitions.shift();
    safe.level = S.level;
  }

  function trackEpisode(time, S, pose) {
    const lv = S.level, th = S.threat, o = safe.open;
    if (lv !== 'clear') {
      if (!o) {
        safe.encounters += 1;
        if (lv === 'stop') safe.stopEvents += 1; else safe.slowEvents += 1;
        safe.open = { startT: time, peak: lv, clearSince: null, object: th?.track.id ?? null, category: th?.track.cat ?? null, reason: th?.why ?? null, ttc: th?.tMin ?? null, robot: { x: +pose.x.toFixed(2), y: +pose.y.toFixed(2) } };
      } else {
        o.clearSince = null;
        if (lv === 'stop' && o.peak !== 'stop') { o.peak = 'stop'; safe.slowEvents -= 1; safe.stopEvents += 1; o.object = th?.track.id ?? o.object; o.reason = th?.why ?? o.reason; o.ttc = th?.tMin ?? o.ttc; }
      }
    } else if (o) {
      o.clearSince ??= time;
      if (time - o.clearSince >= EPISODE_GAP) {
        events.push({ startSimTime: +o.startT.toFixed(2), endSimTime: +o.clearSince.toFixed(2), durationS: +(o.clearSince - o.startT).toFixed(2), peak: o.peak, object: o.object, category: o.category, reason: o.reason, ttc: o.ttc != null ? +o.ttc.toFixed(2) : null, robot: o.robot });
        if (events.length > MAX_EVENTS) events.shift();
        safe.open = null;
      }
    }
  }

  const restore = () => { if (fleet) fleet.update = origUpdate; safety.observe = origObserve; };

  function snapshot() {
    const st = mapper.stats();
    const total = fleetTime.driving + fleetTime.handling + fleetTime.waiting;
    const share = (v) => (total > 0 ? v / total : 0);
    const tIn = safe.timeIn, tSum = tIn.clear + tIn.slow + tIn.stop;
    return {
      simSeconds: +(mapper.simTime - t0).toFixed(1),
      throughput: {
        palletsMovedByForklifts: counts.pallets, amrTotesDelivered: counts.totes, parcelsThroughSortGate: counts.parcels,
        cartonsPalletized: armOk ? counts.cartons : null, palletsBuilt: armOk ? counts.palletsBuilt : null,
        trucksDockedNow: trucks.filter(truckDocked).length, dockArrivals: counts.dockArrivals, trucksTotal: trucks.length,
        perAgent: JSON.parse(JSON.stringify(perAgent)),
      },
      fleet: {
        vehicles: fleet.agents.filter(isVehicle).length,
        utilisationPct: +(100 * share(fleetTime.driving + fleetTime.handling)).toFixed(1),
        drivingPct: +(100 * share(fleetTime.driving)).toFixed(1), handlingPct: +(100 * share(fleetTime.handling)).toFixed(1), waitingPct: +(100 * share(fleetTime.waiting)).toFixed(1),
      },
      mapping: { coveragePct: +(st.coverage * 100).toFixed(1), distanceM: +st.travelled.toFixed(1), scans: st.scans, points: st.points, frontiers: st.frontiers, state: st.state },
      safety: {
        level: safe.level, slowEvents: safe.slowEvents, stopEvents: safe.stopEvents, encounters: safe.encounters,
        timeSeconds: { clear: +tIn.clear.toFixed(1), slow: +tIn.slow.toFixed(1), stop: +tIn.stop.toFixed(1) },
        timePct: tSum > 0 ? { clear: +(100 * tIn.clear / tSum).toFixed(1), slow: +(100 * tIn.slow / tSum).toFixed(1), stop: +(100 * tIn.stop / tSum).toFixed(1) } : { clear: 100, slow: 0, stop: 0 },
      },
    };
  }

  return {
    snapshot, restore,
    events: () => events.concat(safe.open ? [{ startSimTime: +safe.open.startT.toFixed(2), endSimTime: null, peak: safe.open.peak, object: safe.open.object, reason: safe.open.reason, ongoing: true }] : []),
    transitions: () => transitions.slice(), eventCount: () => safe.encounters,
  };
}
