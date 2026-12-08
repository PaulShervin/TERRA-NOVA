// Flow side: overhead parcel sorter with chutes and cages, pack stations, robot palletizer cells, mezzanine + offices.
import { obj } from '../../layout/builder.js';
import { BELT_Z } from './dims.js';

const belt = (name, x, y, len, yaw = 0) => obj('machinery', 'conveyor', { name, material: 'darkSteel', position: [x, y, 0], size: [len, 1.0, BELT_Z], yaw });

function sorter() {
  const chuteXs = [15.5, 19.5, 23.5];
  return [
    belt('sorter_south', 19, -6, 17.4), belt('sorter_north', 19, 6, 17.4),
    belt('sorter_west', 11, 0, 13, Math.PI / 2), belt('sorter_east', 27, 0, 13, Math.PI / 2),
    ...[15, 19.5, 24].map((x, i) => obj('equipment', 'packstation', { name: `pack_station_${i}`, position: [x, 0, 0], size: [2.2, 1.1, 1.8] })),
    ...chuteXs.flatMap((x, i) => [
      obj('machinery', 'chute', { name: `chute_s${i}`, position: [x, -7.3, 0], size: [1.6, 1.0, 3.0], yaw: -Math.PI / 2 }),
      obj('machinery', 'chute', { name: `chute_n${i}`, position: [x, 7.3, 0], size: [1.6, 1.0, 3.0], yaw: Math.PI / 2 }),
      obj('storage', 'cage', { name: `parcel_cage_s${i}`, position: [x, -8.9, 0], size: [1.0, 1.2, 1.6], params: { fill: 0.4 + 0.2 * i } }),
      obj('storage', 'cage', { name: `parcel_cage_n${i}`, position: [x, 8.9, 0], size: [1.0, 1.2, 1.6], params: { fill: 0.7 - 0.1 * i } }),
    ]),
  ];
}

/** Robot palletizer cell: arm pedestal, feed roller conveyor, safety fence (west side has a gap for the conveyor). */
const fence = (name, x, y, len, yaw) => obj('fence', 'fence', { name, material: 'fence', position: [x, y, 0], size: [len, 0.06, 1.8], yaw });

function palletizerCell(tag, cy) {
  return [
    obj('machinery', 'armcell', { name: `arm_cell_${tag}`, position: [32.4, cy, 0], size: [1.0, 1.0, 1.1] }),
    obj('machinery', 'rollconv', { name: `feed_conveyor_${tag}`, position: [29.2, cy, 0], size: [3.2, 0.8, 1.4] }),
    fence(`fence_${tag}_s`, 32.8, cy - 2.6, 6.0, 0),
    fence(`fence_${tag}_n`, 32.8, cy + 2.6, 6.0, 0),
    fence(`fence_${tag}_w0`, 29.8, cy - 1.55, 2.0, Math.PI / 2),
    fence(`fence_${tag}_w1`, 29.8, cy + 1.55, 2.0, Math.PI / 2),
  ];
}

function mezzanine() {
  return [
    obj('platform', 'platform', { name: 'mezzanine', material: 'steel', position: [19, 20, 0], size: [18, 8, 3.6] }),
    obj('platform', 'stairs', { name: 'mezzanine_stairs', material: 'steel', position: [30.4, 20, 0], size: [4.8, 1.2, 3.45] }),
    ...[14, 19, 24].map((x, i) => obj('pillar', 'box', { name: `mezz_column_${i}`, material: 'columnBlue', position: [x, 16.3, 0], size: [0.4, 0.4, 3.45] })),
    obj('office', 'office', { name: 'office_ops', position: [14, 20, 3.6], size: [6, 5, 3.0] }),
    obj('office', 'office', { name: 'office_control', position: [23, 20, 3.6], size: [6, 5, 3.0] }),
    ...[12.5, 17, 21.5, 25.6].map((x, i) => obj('rack', 'rack', { name: `under_mezz_rack_${i}`, position: [x, 23.4, 0], size: [i === 3 ? 3.6 : 4.0, 1.0, 3.0], material: i % 2 ? 'rackBlue' : 'rackOrange' })),
  ];
}

export function buildFlow() {
  return [...sorter(), ...palletizerCell('a', -7), ...palletizerCell('b', 7), ...mezzanine()];
}
