// Camera views, lighting and floor-wear placements tuned for the 72 x 48 m warehouse.
export const WAREHOUSE_VIEWS = {
  isometric: { pos: [-14, -66, 84], target: [0, 0, 0], fov: 38 },
  top: { pos: [0, -0.5, 118], target: [0, 0, 0], fov: 45 },
  robot: { pos: [-33.5, -5.5, 3.2], target: [-25, -1.5, 0.8], fov: 60 },
};
export const WAREHOUSE_LIGHTING = { lampIntensity: 150, lampDistance: 42, sunIntensity: 1.25, sunHeight: 60 };
// [kind, x, y, size, yaw]
export const WAREHOUSE_DECALS = [
  ['oil', -10, -10.3, 2.4, 0.4], ['oil', 24, -12, 2.6, 1.0], ['oil', -30, -6, 2.4, 0.3], ['oil', 12, 3, 2.8, 2.0],
  ['skid', -14, -10.3, 8, 0], ['skid', -20, -20.7, 10, 0], ['skid', 20, -20.7, 10, 0], ['skid', 6, 2, 10, Math.PI / 2],
  ['skid', -13.5, 0, 10, Math.PI / 2], ['skid', 19, -11.9, 12, 0], ['skid', -13, 13.6, 9, 0],
];
