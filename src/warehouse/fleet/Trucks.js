// Dock trucks: parked ones sit at their bay, cycling ones back in, wait with the dock light green, then pull out.
import { rosToThree } from '../../core/coords.js';
import { buildTruck } from '../models/vehicles.js';
import { TRUCKS, TRUCK_DOCK_Y } from './routes.js';

const ease = (t) => t * t * (3 - 2 * t);
const T_IN = 12, T_DWELL = 40, T_OUT = 12, T_AWAY = 10, APPROACH = 46;

export function createTrucks(m) {
  const trucks = TRUCKS.map((spec) => {
    const t = buildTruck(m, spec);
    t.root.rotation.y = -Math.PI / 2; // cab points south (-y); the trailer rear faces the dock
    t.root.position.copy(rosToThree([spec.x, TRUCK_DOCK_Y, 0]));
    return { ...t, spec };
  });
  const place = (tr, y, moving) => {
    tr.root.position.copy(rosToThree([tr.spec.x, y, 0]));
    if (moving) tr.wheels.forEach((w) => w.rotateY(moving * 0.1));
  };
  function update(time) {
    for (const tr of trucks) {
      if (!tr.spec.cycle) continue;
      const ph = (time + tr.spec.cycle.offset) % (T_IN + T_DWELL + T_OUT + T_AWAY);
      tr.root.visible = true;
      if (ph < T_IN) place(tr, TRUCK_DOCK_Y - APPROACH * (1 - ease(ph / T_IN)), 1);
      else if (ph < T_IN + T_DWELL) place(tr, TRUCK_DOCK_Y, 0);
      else if (ph < T_IN + T_DWELL + T_OUT) place(tr, TRUCK_DOCK_Y - APPROACH * ease((ph - T_IN - T_DWELL) / T_OUT), -1);
      else tr.root.visible = false;
    }
  }
  update(0);
  return { group: trucks.map((t) => t.root), update, dispose: () => trucks.forEach((t) => t.root.traverse((o) => { if (o.isMesh) o.geometry.dispose(); })) };
}
