// Fleet route data (pure, ROS metres). Kept separate so the headless validator can check every lane against the layout.
import { LANES } from '../layout/dims.js';

const { apronY, southCrossY, northCrossY, pedY, crossAisleX } = LANES;
const P = Math.PI / 2;

export const AMR_ROUTES = [
  { id: 'amr_loop', tint: 'amrBlue', speed: 1.4, wps: [
    { x: -27, y: southCrossY }, { x: -10, y: southCrossY, tote: true, dwell: 1.5 }, { x: 6, y: southCrossY },
    { x: 6, y: 1.6 }, { x: 6, y: northCrossY, tote: false, dwell: 1.5 }, { x: -10, y: northCrossY }, { x: -27, y: northCrossY }, { x: -27, y: 1.6 },
  ] },
  { id: 'amr_aisle_a', tint: 'amrBlue', speed: 1.2, wps: [
    { x: crossAisleX, y: southCrossY }, { x: crossAisleX, y: -4 }, { x: -23.5, y: -4, tote: true, dwell: 2 },
    { x: crossAisleX, y: -4 }, { x: -3.5, y: -4, tote: false, dwell: 2 }, { x: crossAisleX, y: -4 },
  ] },
  { id: 'amr_aisle_b', tint: 'amrBlue', speed: 1.2, wps: [
    { x: crossAisleX, y: northCrossY }, { x: crossAisleX, y: 8 }, { x: -3.5, y: 8, tote: true, dwell: 2 },
    { x: crossAisleX, y: 8 }, { x: -23.5, y: 8, tote: false, dwell: 2 }, { x: crossAisleX, y: 8 },
  ] },
  { id: 'amr_ship_south', tint: 'amrBlue', speed: 1.5, wps: [
    { x: 9, y: -11.9 }, { x: 32, y: -11.9, tote: true, dwell: 2 }, { x: 9, y: -11.9, tote: false, dwell: 2 },
  ] },
  { id: 'amr_ship_north', tint: 'amrBlue', speed: 1.5, wps: [
    { x: 9, y: 12.6 }, { x: 32, y: 12.6, tote: true, dwell: 2 }, { x: 9, y: 12.6, tote: false, dwell: 2 },
  ] },
];

const take = (x, y, hide = []) => ({ x, y, face: P, lift: 0.12, carry: true, hide, liftAfter: 0.45, dwell: 1.0 });
const drop = (x, y, show = []) => ({ x, y, face: P, lift: 0.12, carry: false, show, liftAfter: 0.2, dwell: 0.8 });

/** Forklift shuttling pallets dock -> slot A/B/C -> dock along the apron lane. sign = +1 receiving, -1 shipping (mirror). */
function apron(sign, id) {
  const X = (v) => sign * v;
  return { id, speed: 1.9, slots: [
    { name: 'A', x: X(26.5), y: -19.5 }, { name: 'B', x: X(16), y: -19.5 }, { name: 'C', x: X(6.5), y: -19.5 },
  ], wps: [
    { x: X(34.5), y: apronY },
    take(X(31), apronY), drop(X(26.5), apronY, ['A']),
    take(X(21), apronY), drop(X(16), apronY, ['B']),
    take(X(26.5), apronY, ['A']), drop(X(6.5), apronY, ['C']),
    take(X(16), apronY, ['B']), drop(X(21), apronY),
    take(X(6.5), apronY, ['C']), drop(X(31), apronY),
  ] };
}

export const FORKLIFT_ROUTES = [
  apron(-1, 'fork_recv'),
  apron(1, 'fork_ship'),
  { id: 'fork_rack', speed: 1.4, initCarry: true, slots: [], wps: [
    { x: -14.5, y: 2 },
    { x: -19.5, y: 2, face: P, lift: 3.8, carry: false, liftAfter: 0.3, dwell: 0.8 }, // put-away into the upper rack level
    { x: -22.5, y: 2, face: -P, lift: 1.9, carry: true, liftAfter: 0.3, dwell: 0.8 }, // retrieve from the opposite row
  ] },
];

const walk = (id, a, b) => ({ id, speed: 0.95, wps: [{ x: a[0], y: a[1], dwell: 1.5 }, { x: b[0], y: b[1], dwell: 1.5 }] });
export const WALKER_ROUTES = [
  walk('walker_recv', [-34, pedY], [-8, pedY]),
  walk('walker_ship', [9, pedY], [34, pedY]),
  walk('walker_west', [-33.3, -1], [-33.3, 10]),
  walk('walker_mezz', [9, 15.2], [31, 15.2]),
];

/** Workers standing at the pack stations (position, facing). */
export const STATION_WORKERS = [[15, -1.15, P], [19.5, -1.15, P], [24, -1.15, P]];

/** Overhead sorter loop (belt centre-line, CCW) and parcel count. */
export const SORTER_PATH = [[11, -6], [27, -6], [27, 6], [11, 6]];

/** Robot palletizer cells: arm base, pick point (end of feed conveyor), pallet centre. */
export const ARM_CELLS = [
  { id: 'arm_a', base: [32.4, -7], pick: [30.5, -7], pallet: [34.6, -7] },
  { id: 'arm_b', base: [32.4, 7], pick: [30.5, 7], pallet: [34.6, 7] },
];

/** Dock trucks: door x, cab colour, cycling (arrives / leaves) or parked. */
export const TRUCKS = [
  { x: -31, cab: 'truckBlue', trailer: 'truckWhite' }, { x: -16, cab: 'truckRed', trailer: 'truckWhite' },
  { x: -11, cab: 'truckBlue', trailer: 'truckWhite', cycle: { offset: 0 } },
  { x: 16, cab: 'truckRed', trailer: 'truckWhite' }, { x: 26, cab: 'truckBlue', trailer: 'truckWhite' },
  { x: 31, cab: 'truckRed', trailer: 'truckWhite', cycle: { offset: 45 } },
];
export const TRUCK_DOCK_Y = -32.75; // truck origin when the trailer rear touches the dock bumpers
