// All values in metres, ROS axes (x east, y north, z up). Origin = centre of the warehouse floor.
export const WH = { xMin: -36, xMax: 36, yMin: -24, yMax: 24 };
export const WALL_H = 10.5;
export const WALL_T = 0.4;
export const CEILING_Y = 10.6;
export const ROBOT = { spawn: [-28.5, -1.5, 0], yaw: 0, radius: 0.5 };

export const DOCK_X_RECV = [-31, -26, -21, -16, -11];
export const DOCK_X_SHIP = [11, 16, 21, 26, 31];
export const BELT_Z = 3.2; // overhead sorter belt height

// Pedestrian + vehicle lanes (ROS xy) reused by the layout markings, the fleet routes and the validator.
export const LANES = {
  apronY: -20.7, // forklift lane in front of the dock doors (carried pallet lands ~1.2 m ahead of the centre)
  southCrossY: -10.3, // main cross lane south of the racks
  northCrossY: 13.6, // cross lane north of the racks
  pedY: -13.2, // pedestrian walkway behind the staging rows
  aisleYs: [-4, 2, 8], // rack aisles
  crossAisleX: -13.5,
  eastLaneX: 6,
};

export const NAV_PATH = [[-27, -10.3], [6, -10.3], [6, 13.6], [-27, 13.6]];
