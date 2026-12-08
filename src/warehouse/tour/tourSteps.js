// Scripted demo tour. Camera poses are in ROS axes [x, y, z] (converted to three = (x, z, -y) by the engine).
// cam(ctx, t, step) -> { pos, target, fov, pos2?, target2? }; pos2/target2 give a slow drift over the step.
// live(ctx) -> small HTML line refreshed every frame (real numbers from the KPI tracker / safety state).
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const ahead = (p, d, z) => [p.x + Math.cos(p.yaw) * d, p.y + Math.sin(p.yaw) * d, z];

const follow = (id, off, look = [0, 0, 1.2]) => (ctx) => {
  const s = ctx.agent(id).state;
  return { pos: add([s.x, s.y, 0], off), target: add([s.x, s.y, 0], look), fov: 45 };
};
const chase = (back = 6, z = 3.4) => (ctx) => {
  const p = ctx.robot;
  return { pos: ahead(p, -back, z), target: ahead(p, 3.5, 0.5), fov: 50 };
};

const SAFETY_TXT = {
  clear: 'Safety layer: CLEAR - full speed',
  slow: 'Safety layer: SLOW - speed limited to 35 %',
  stop: 'Safety layer: STOP - robot holds until the path is clear',
};

export const TOUR_STEPS = [
  {
    id: 'overview', kicker: 'Overview', title: 'A live robotic distribution warehouse',
    text: 'A 72 x 48 m hall simulated in real time: dock trucks, forklifts, AMRs, an overhead parcel sorter and palletizing robots, with people walking the aisles. One mapping robot explores it with LiDAR only.',
    dur: 9, move: 2.5, cam: () => ({ pos: [-14, -66, 84], target: [0, 0, 0], pos2: [18, -62, 70], fov: 38 }),
  },
  {
    id: 'docks', kicker: 'Receiving', title: 'Receiving docks and trucks',
    text: 'Trailers back onto the dock bumpers, wait while they are unloaded, then pull away. Cycling trucks arrive on a timetable; the others stay docked.',
    dur: 10, move: 3, cam: () => ({ pos: [-44, -92, 26], target: [-21, -32, 2.5], pos2: [-6, -88, 24], target2: [-17, -32, 2.5], fov: 42 }),
    live: (c) => { const t = c.kpi.throughput; return `Trucks at dock: <b>${t.trucksDockedNow}/${t.trucksTotal}</b> &middot; arrivals so far: <b>${t.dockArrivals}</b>`; },
  },
  {
    id: 'handoff', kicker: 'Forklift hand-off', title: 'Dock to staging by forklift',
    text: 'The receiving forklift lifts a pallet at the dock apron, drives it to staging lanes A / B / C and sets it down, then shuffles the next one. The shipping side mirrors it. Agents yield to anything in their path.',
    dur: 12, move: 3, cam: follow('fork_recv', [7, 16, 8], [0, 0, 1.2]),
    live: (c) => `Pallets moved by forklifts: <b>${c.kpi.throughput.palletsMovedByForklifts}</b>`,
  },
  {
    id: 'racks', kicker: 'Rack aisles', title: 'AMR totes and forklift put-away',
    text: 'AMRs shuttle totes into the rack aisles while a reach forklift raises a pallet to the upper rack level for put-away, then retrieves one from the opposite row.',
    dur: 11, move: 3, cam: follow('fork_rack', [-1, -4, 24], [0, 0.5, 0]),
    live: (c) => `AMR totes delivered: <b>${c.kpi.throughput.amrTotesDelivered}</b> &middot; pallets moved: <b>${c.kpi.throughput.palletsMovedByForklifts}</b>`,
  },
  {
    id: 'sorter', kicker: 'Sortation', title: 'Overhead sorter loop',
    text: 'Parcels circulate on the overhead sorter belt above the pack stations, where operators pick and pack.',
    dur: 8, move: 3, cam: () => ({ pos: [9, -12, 11], target: [19, 0, 3], pos2: [26, -13, 12], fov: 50 }),
    live: (c) => `Parcels through the sort gate: <b>${c.kpi.throughput.parcelsThroughSortGate}</b>`,
  },
  {
    id: 'palletizer', kicker: 'Palletizing', title: 'Robot palletizing arm',
    text: 'A 2-link arm picks cartons from the feed conveyor and builds a 3-layer pallet (12 cartons), then the pallet is cleared and the cycle restarts.',
    dur: 9, move: 3, cam: () => ({ pos: [24, -17, 9], target: [32.4, -7, 1.6], pos2: [27, -18, 8.5], fov: 50 }),
    live: (c) => { const t = c.kpi.throughput; return `Cartons palletized: <b>${t.cartonsPalletized ?? 'n/a'}</b> &middot; pallets completed: <b>${t.palletsBuilt ?? 'n/a'}</b>`; },
  },
  {
    id: 'robot-eye', kicker: 'Mapping robot', title: 'Robot-eye view: GPS-denied exploration',
    text: 'This is what the mapping robot sees. With no GPS it builds a 3D point map from LiDAR alone and picks the next frontier itself - active exploration, no pre-built map. Map points can be coloured by height or by semantic class (Controls > Map).',
    dur: 11, move: 2.5, onEnter: (c) => c.setSim(2),
    cam: (c) => ({ pos: ahead(c.robot, 0.45, 1.05), target: ahead(c.robot, 9, 0.7), fov: 68 }),
    live: (c) => { const m = c.kpi.mapping; return `Coverage <b>${m.coveragePct} %</b> &middot; ${m.distanceM} m travelled &middot; state: ${m.state}`; },
  },
  {
    id: 'chase', kicker: 'Mapping robot', title: 'Chasing the robot as the map grows',
    text: 'Coloured points are the map built so far (height colouring). Frontier-based exploration drives the robot toward the edge between known and unknown space.',
    dur: 8, move: 2.5, cam: chase(7, 4.2),
    live: (c) => { const m = c.kpi.mapping; return `Coverage <b>${m.coveragePct} %</b> &middot; ${m.points.toLocaleString()} map points &middot; ${m.frontiers} frontiers`; },
  },
  {
    id: 'avoidance', kicker: 'Dynamic obstacles', title: 'Safety layer: predict, slow, stop',
    text: 'Moving people, AMRs and forklifts are tracked and kept out of the static map. Each track is predicted 3 s ahead: arrows show velocity x 3 s. A predicted conflict slows the robot; an imminent one stops it. The sim runs at 8x until the robot meets a mover, then returns to real time.',
    dur: 12, maxDur: 34, move: 2.5, cam: chase(6, 3.6),
    onEnter: (c) => { c.setSim(8); c.showAvoidance(true); c.state.evAtEnter = c.eventCount(); c.state.firstEvT = null; c.state.staged = false; },
    hold: (c, t) => {
      const got = c.eventCount() > c.state.evAtEnter;
      if (got && c.state.firstEvT == null) { c.state.firstEvT = t; c.setSim(1); }
      if (!got && !c.state.staged && t > 14) { c.state.staged = true; c.stageConflict(); }
      return got ? t - c.state.firstEvT < 9 : true;
    },
    live: (c) => {
      const S = c.safety, th = S.threat;
      const who = th ? ` &middot; ${th.track.id}${th.tMin != null ? ` (TTC ${th.tMin.toFixed(1)} s)` : ''}` : '';
      return `<b>${SAFETY_TXT[S.level]}</b>${who}${c.state.staged ? ' &middot; <i>encounter staged: robot placed in a vehicle lane</i>' : ''}`;
    },
  },
  {
    id: 'summary', kicker: 'Summary', title: 'Run summary', summary: true, dur: 0, move: 3,
    cam: () => ({ pos: [-14, -66, 84], target: [0, 0, 0], fov: 38 }),
    onEnter: (c) => c.setSim(1),
  },
];
