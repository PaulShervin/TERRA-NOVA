// Storage side of the warehouse: high-bay racking, staged pallet rows, cold room and the charging / maintenance strip.
import { obj } from '../../layout/builder.js';
import { DOCK_X_RECV } from './dims.js';

const RACK_H = 6.4;
const BLOCK_Y = [-7, -1, 5, 11]; // back-to-back rack blocks, 3.4 m aisles between them
const HALF_X = [-20, -7]; // two 10 m halves split by a 3 m cross aisle at x = -13.5

function racking() {
  return BLOCK_Y.flatMap((cy, b) => [-0.75, 0.75].flatMap((dy, r) => HALF_X.map((hx, h) => obj('rack', 'prack', {
    name: `rack_b${b}_r${r}_h${h}`, position: [hx, cy + dy, 0], size: [10, 1.1, RACK_H], params: { bays: 4, levels: 4, fill: 0.85 },
  }))));
}

const row = (name, x0, x1, y) => obj('storage', 'palletrow', {
  name, position: [(x0 + x1) / 2, y, 0], size: [x1 - x0, 1.0, 1.7], params: { count: Math.max(1, Math.floor((x1 - x0) / 1.3)) },
});

/** Staged pallets in front of the docks, mirrored for the shipping side. */
function staging() {
  const r1 = [[-33.3, -29.5], [-24.0, -18.5], [-13.0, -9.5]];
  const r2 = [[-33, -27], [-23, -17], [-13, -8]];
  const mirror = ([a, b]) => [-b, -a];
  return [
    ...r1.map((s, i) => row(`stage_recv_a${i}`, ...s, -18.4)), ...r2.map((s, i) => row(`stage_recv_b${i}`, ...s, -15.0)),
    ...r1.map((s, i) => row(`stage_ship_a${i}`, ...mirror(s), -18.4)), ...r2.map((s, i) => row(`stage_ship_b${i}`, ...mirror(s), -15.0)),
  ];
}

function coldRoom() {
  const w = (name, x, y, sx, sy) => obj('wall', 'box', { name, material: 'coldWall', position: [x, y, 0], size: [sx, sy, 6.0] });
  const t = 0.3;
  return [
    w('cold_s0', -35, 15, 2, t), w('cold_s1', -28.5, 15, 3, t), // door gap x -34..-30
    w('cold_e0', -27, 17, t, 4), w('cold_e1', -27, 23.5, t, 1), // door gap y 19..23
    obj('wall', 'box', { name: 'cold_curtain_s', material: 'curtain', position: [-32, 15, 0], size: [3.9, 0.06, 2.8], params: { decor: true } }),
    obj('wall', 'box', { name: 'cold_curtain_e', material: 'curtain', position: [-27, 21, 0], size: [0.06, 3.9, 2.8], params: { decor: true } }),
    obj('rack', 'prack', { name: 'cold_rack_1', position: [-35.05, 19.5, 0], size: [8, 1.1, 5.2], yaw: Math.PI / 2, params: { bays: 3, levels: 3, fill: 0.9 } }),
    obj('rack', 'prack', { name: 'cold_rack_2', position: [-31.4, 19.5, 0], size: [8, 1.1, 5.2], yaw: Math.PI / 2, params: { bays: 3, levels: 3, fill: 0.9 } }),
    obj('equipment', 'cabinet', { name: 'cold_compressor_1', material: 'rackGrey', position: [-33, 24 - 0.6, 0], size: [1.6, 0.9, 1.6] }),
  ];
}

function westStrip() {
  const chargers = [-10, -8, -6, -4, -2].map((y, i) => obj('equipment', 'charger', { name: `charger_${i}`, position: [-35.7, y, 0], size: [0.5, 0.9, 1.3] }));
  const parked = [-10, -8, -6, -4].map((y, i) => obj('equipment', 'amr', { name: `amr_parked_${i}`, position: [-34.7, y, 0], size: [1.0, 0.68, 1.2], yaw: Math.PI, params: { loaded: i % 2 === 0 } }));
  return [
    ...chargers, ...parked,
    obj('machinery', 'wrapper', { name: 'stretch_wrapper', position: [-30.5, -8, 0], size: [2.4, 2.4, 2.8] }),
    obj('equipment', 'workbench', { name: 'workbench_1', material: 'wood', position: [-35.4, 2, 0], size: [3.0, 0.9, 1.0], yaw: Math.PI / 2 }),
    obj('equipment', 'cabinet', { name: 'toolbox_1', material: 'toolRed', position: [-35.6, 4.6, 0], size: [0.6, 0.8, 1.2], yaw: Math.PI / 2 }),
    obj('equipment', 'cabinet', { name: 'toolbox_2', material: 'toolRed', position: [-35.6, 5.6, 0], size: [0.6, 0.8, 1.2], yaw: Math.PI / 2 }),
    obj('vehicle', 'forklift', { name: 'forklift_parked_1', position: [-31, 4.5, 0], size: [3.0, 1.1, 2.2], yaw: Math.PI / 2 }),
    obj('vehicle', 'forklift', { name: 'forklift_parked_2', position: [-31, 8.6, 0], size: [3.0, 1.1, 2.2], yaw: Math.PI / 2, params: { loaded: true } }),
    ...[-34.6, -33.4, -32.2, -31.0].map((x, i) => obj('storage', 'cage', { name: `returns_cage_${i}`, position: [x, 11.6, 0], size: [1.0, 1.2, 1.7], params: { fill: 0.5 + 0.15 * i } })),
    ...[-4, 2, 8].map((y, i) => obj('equipment', 'cabinet', { name: `aisle_sign_${i}`, material: 'signBlue', position: [-25.6, y, 5.6], size: [0.06, 1.4, 0.7], params: { decor: true } })),
  ];
}

export const DOCK_SLOT_X = { recv: DOCK_X_RECV };
export function buildStorage() {
  return [...racking(), ...staging(), ...coldRoom(), ...westStrip()];
}
