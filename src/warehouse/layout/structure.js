// Shell of the warehouse: floor, yard, walls, pilasters, dock doors, roof steel, HVAC and floor markings.
import { obj, wallAlongX, wallAlongY } from '../../layout/builder.js';
import { WH, WALL_H, WALL_T, DOCK_X_RECV, DOCK_X_SHIP, LANES } from './dims.js';

const { xMin, xMax, yMin, yMax } = WH;
const line = (mat, name, x, y, sx, sy) => obj('pathway', 'box', { name, material: mat, position: [x, y, 0], size: [sx, sy, 0.02] });

function walls() {
  const t = WALL_T, h = WALL_H;
  const clad = (w) => ({ ...w, material: 'cladding' });
  return [
    wallAlongX(yMin - t / 2, xMin - t, xMax + t, h, t, 'outer_south'),
    wallAlongX(yMax + t / 2, xMin - t, xMax + t, h, t, 'outer_north'),
    wallAlongY(xMin - t / 2, yMin, yMax, h, t, 'outer_west'),
    wallAlongY(xMax + t / 2, yMin, yMax, h, t, 'outer_east'),
  ].map(clad);
}

function pilasters() {
  const spots = [
    ...[-28.5, -23.5, -18.5, -13.5, -8.5, 0, 8.5, 13.5, 18.5, 23.5, 28.5, 33.5].map((x) => [x, yMin + 0.3]),
    ...[-18, -6, 6, 30].map((x) => [x, yMax - 0.3]),
    ...[-12, 0, 12].flatMap((y) => [[xMin + 0.3, y], [xMax - 0.3, y]]),
  ];
  return spots.flatMap(([x, y], i) => [
    obj('pillar', 'box', { name: `pilaster_${i}`, material: 'columnBlue', position: [x, y, 0], size: [0.6, 0.6, WALL_H] }),
    obj('pillar', 'box', { name: `pilaster_${i}_band`, material: 'hazard', position: [x, y, 0], size: [0.64, 0.64, 1.3], params: { decor: true } }),
    ...(i % 3 === 0 ? [obj('equipment', 'cabinet', { name: `extinguisher_${i}`, material: 'toolRed', position: [x, y + (y > 0 ? -0.4 : 0.4), 1.2], size: [0.16, 0.16, 0.5], params: { decor: true } })] : []),
  ]);
}

function roofSteel() {
  const trusses = [-32, -24, -16, -8, 0, 8, 16, 24, 32].map((x, i) => obj('pillar', 'box', {
    name: `roof_truss_${i}`, material: 'steel', position: [x, 0, 9.6], size: [0.3, 48, 0.8],
  }));
  const purlins = [-20, -12, -4, 4, 12, 20].map((y, i) => obj('pillar', 'box', {
    name: `roof_purlin_${i}`, material: 'steel', position: [0, y, 10.2], size: [72, 0.2, 0.2],
  }));
  return [...trusses, ...purlins];
}

function hvac() {
  return [
    obj('pipe', 'pipe_h', { name: 'duct_south', material: 'duct', position: [0, -14, 8.3], size: [68, 0.55, 0.55] }),
    obj('pipe', 'pipe_h', { name: 'duct_north', material: 'duct', position: [0, 14, 8.3], size: [68, 0.55, 0.55] }),
    obj('pipe', 'pipe_h', { name: 'sprinkler_main_a', material: 'pipeRed', position: [0, -6, 8.9], size: [68, 0.25, 0.25] }),
    obj('pipe', 'pipe_h', { name: 'sprinkler_main_b', material: 'pipeRed', position: [0, 6, 8.9], size: [68, 0.25, 0.25] }),
  ];
}

function docks() {
  const doors = [...DOCK_X_RECV, ...DOCK_X_SHIP].map((x, i) => obj('dock', 'dockdoor', {
    name: `dock_door_${i + 1}`, position: [x, yMin + 0.04, 0], size: [3.4, 0.3, 4.2], params: { decor: true, status: i % 3 === 1 ? 'red' : 'green' },
  }));
  const bayLines = [...DOCK_X_RECV, ...DOCK_X_SHIP].flatMap((x, i) => [-1.9, 1.9].map((o) => line('pathWhite', `bay_line_${i}_${o}`, x + o, -33, 0.12, 17.5)));
  return [
    obj('floor', 'floor', { name: 'yard_asphalt', material: 'asphalt', position: [0, -42, -0.12], size: [120, 36, 0.1] }),
    ...doors, ...bayLines,
  ];
}

function markings() {
  const out = [];
  LANES.aisleYs.forEach((y, i) => [-1.55, 1.55].forEach((o) => out.push(line('pathway', `aisle_${i}_edge_${o}`, -13.5, y + o, 23, 0.1))));
  out.push(line('pathway', 'apron_edge_recv', -22, -22.5, 28, 0.12), line('pathway', 'apron_edge_ship', 22, -22.5, 28, 0.12));
  out.push(line('pathGreen', 'ped_recv', -20, LANES.pedY, 28, 0.9), line('pathGreen', 'ped_ship', 21, LANES.pedY, 26, 0.9));
  out.push(line('pathBlue', 'amr_lane_south', -10.5, LANES.southCrossY, 33, 0.14), line('pathBlue', 'amr_lane_east', LANES.eastLaneX, 1.65, 0.14, 24));
  out.push(line('pathBlue', 'amr_lane_north', -10.5, LANES.northCrossY, 33, 0.14));
  // staging slot outlines (white boxes) for the dynamic pallet hand-offs
  for (const [sx, name] of [[-26.5, 'A'], [-16, 'B'], [-6.5, 'C'], [26.5, 'A2'], [16, 'B2'], [6.5, 'C2']]) {
    out.push(line('pathWhite', `slot_${name}_n`, sx, -18.65, 1.7, 0.08), line('pathWhite', `slot_${name}_s`, sx, -20.35, 1.7, 0.08));
    out.push(line('pathWhite', `slot_${name}_w`, sx - 0.85, -19.5, 0.08, 1.7), line('pathWhite', `slot_${name}_e`, sx + 0.85, -19.5, 0.08, 1.7));
  }
  return out.filter(Boolean);
}

export function buildStructure() {
  return [
    obj('floor', 'floor', { name: 'warehouse_floor', material: 'floorWH', position: [0, 0, -0.1], size: [72, 48, 0.1] }),
    ...walls(), ...pilasters(), ...roofSteel(), ...hvac(), ...docks(), ...markings(),
  ];
}
