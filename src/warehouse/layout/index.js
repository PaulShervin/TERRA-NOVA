import { resetIds } from '../../layout/builder.js';
import { buildStructure } from './structure.js';
import { buildStorage } from './storage.js';
import { buildFlow } from './flow.js';
import { WH, ROBOT, NAV_PATH, CEILING_Y, WALL_H } from './dims.js';

const ZONES = [
  { id: 'Z1', name: 'Receiving Docks', bounds: [-36, -24, -6, -12], anchor: [-21, -21, 4.4] },
  { id: 'Z2', name: 'Shipping Docks', bounds: [6, -24, 36, -12], anchor: [21, -21, 4.4] },
  { id: 'Z3', name: 'High-Bay Storage', bounds: [-25, -12, -2, 14], anchor: [-13.5, 2, 6.8] },
  { id: 'Z4', name: 'Sortation & Packing', bounds: [8, -10, 30, 10], anchor: [19, 0, 3.3] },
  { id: 'Z5', name: 'Cold Storage', bounds: [-36, 15, -27, 24], anchor: [-31.5, 19.5, 6.0] },
  { id: 'Z6', name: 'Offices & Mezzanine', bounds: [10, 16, 28, 24], anchor: [19, 20, 6.8] },
  { id: 'Z7', name: 'AMR Charging & Maintenance', bounds: [-36, -12, -26, 12], anchor: [-35.7, -6, 1.5] },
  { id: 'Z8', name: 'Robotic Palletizing', bounds: [29, -10, 36, 10], anchor: [32.4, -7, 1.6] },
];

const LAMPS = [-28, -14, 0, 14, 28].flatMap((x) => [-18, -6, 6, 18].map((y) => [x, y, 9.2]));

const LEGEND = [['Floor', 'floor'], ['Wall', 'wall'], ['Rack', 'rack'], ['Pallet / cargo', 'storage'], ['Machine', 'machinery'],
  ['Vehicle', 'vehicle'], ['Person', 'person'], ['Dock', 'dock'], ['Pillar', 'pillar']];

/** Full warehouse description as plain JSON (same schema as the industrial layout; metres, ROS axes). */
export function buildWarehouseLayout() {
  resetIds();
  const objects = [...buildStructure(), ...buildStorage(), ...buildFlow()];
  const b = WH;
  return {
    meta: {
      name: 'robotic_distribution_warehouse',
      units: 'metres',
      frame: 'ROS REP-103 (x fwd, y left, z up, yaw CCW)',
      note: 'position = base-centre of object; size = [x,y,z] extents in object local frame. Moving fleet (AMRs, forklifts, people, trucks) is simulated on top of this static layout.',
      bounds: b,
      ceilingY: CEILING_Y,
      hallHeight: WALL_H,
      mapClipY: 8.2,
      inflations: [0.6, 0.5, 0.4], // planner margin >= robot radius (0.55 m) so passing a standing vehicle never grazes
      legend: LEGEND,
      details: [
        ['&#9635;', `Area : ${b.xMax - b.xMin} m &times; ${b.yMax - b.yMin} m &times; ${WALL_H} m`],
        ['&#9776;', `Zones : ${ZONES.length} (${ZONES[0].id}&ndash;${ZONES.at(-1).id})`],
        ['&#10059;', '10 dock doors &middot; 16 rack rows (4 levels)'],
        ['&#10010;', 'Overhead sorter &middot; 2 palletizer arms'],
        ['&#10070;', 'Live fleet : 5 AMRs, 3 forklifts,<br>workers, trucks, parcels'],
      ],
    },
    robot: { spawn: ROBOT.spawn, yaw: ROBOT.yaw, radius: ROBOT.radius },
    zones: ZONES,
    navPath: NAV_PATH,
    lights: LAMPS,
    objects,
  };
}
