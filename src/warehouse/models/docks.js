// Loading-dock door set into the south wall (decor: the wall itself is the LiDAR obstacle).
// Local frame: y = 0 is the wall's inner face, +y points into the hall.
import { createBatch } from '../boxBatch.js';

export function dockdoor(e, m) {
  const [W, , H] = e.size; // 3.4 x - x 4.2
  const b = createBatch();
  const hw = W / 2;
  b.box('dockFrame', [0.22, 0.14, H - 0.2], [-hw - 0.05, 0.07, (H - 0.2) / 2]);
  b.box('dockFrame', [0.22, 0.14, H - 0.2], [hw + 0.05, 0.07, (H - 0.2) / 2]);
  b.box('dockFrame', [W + 0.5, 0.14, 0.26], [0, 0.07, H - 0.2]);
  b.box('dockDoor', [W, 0.08, H - 0.45], [0, 0.05, (H - 0.45) / 2 + 0.02]);
  for (let z = 0.3; z < H - 0.45; z += 0.3) b.box('darkSteel', [W, 0.1, 0.03], [0, 0.06, z]);
  b.box('rackGrey', [W - 0.5, 2.0, 0.08], [0, 1.1, 0.04]); // dock leveler plate
  b.box('dockFrame', [W - 0.5, 0.12, 0.09], [0, 2.14, 0.05]);
  b.box('bumper', [0.3, 0.25, 0.5], [-hw - 0.25, 0.15, 1.1]);
  b.box('bumper', [0.3, 0.25, 0.5], [hw + 0.25, 0.15, 1.1]);
  b.box(e.params?.status === 'red' ? 'signRed' : 'signGreen', [0.28, 0.1, 0.28], [0, 0.16, H + 0.08]);
  b.box('signBlue', [0.5, 0.06, 0.4], [hw + 0.55, 0.1, H - 0.9]);
  b.box('darkSteel', [0.06, 0.5, 0.06], [hw + 0.2, 0.3, 3.4]);
  b.box('ledCyan', [0.22, 0.18, 0.1], [hw + 0.2, 0.58, 3.4]);
  return b.build(e, m);
}
