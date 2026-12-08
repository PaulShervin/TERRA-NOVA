// Storage composites: selective pallet racking, floor pallet rows and roll cages. All built through merged batches.
import { createBatch, seeded } from '../boxBatch.js';

const CARTONS = ['carton1', 'carton2', 'carton3', 'cartonWhite'];
const pick = (rng, list) => list[Math.floor(rng() * list.length)];

/** Wooden pallet (deck + runners), top surface at cz + 0.14. */
export function addPallet(b, cx, cy, cz, w, d) {
  b.box('pallet', [w, d, 0.04], [cx, cy, cz + 0.12]);
  for (const oy of [-d / 2 + 0.07, 0, d / 2 - 0.07]) b.box('pallet', [w, 0.1, 0.1], [cx, cy + oy, cz + 0.05]);
}

/** Cartons stacked on a pallet; returns the load height so callers can stack/wrap. */
export function addLoad(b, rng, cx, cy, cz, w, d, maxH) {
  const z0 = cz + 0.14;
  const kind = rng();
  let h = 0.55 + rng() * Math.max(0.1, maxH - 0.55);
  h = Math.min(h, maxH);
  if (kind < 0.45) { // single block stacked in two tones
    const h1 = h * 0.55;
    b.box(pick(rng, CARTONS), [w - 0.06, d - 0.06, h1], [cx, cy, z0 + h1 / 2]);
    b.box(pick(rng, CARTONS), [w - 0.1, d - 0.1, h - h1], [cx, cy, z0 + h1 + (h - h1) / 2]);
  } else if (kind < 0.8) { // 2x2 cartons, two layers
    const cw = (w - 0.06) / 2, cd = (d - 0.06) / 2, ch = h / 2;
    for (const ix of [-1, 1]) for (const iy of [-1, 1]) for (const l of [0, 1]) {
      b.box(pick(rng, CARTONS), [cw - 0.02, cd - 0.02, ch - 0.02], [cx + (ix * cw) / 2, cy + (iy * cd) / 2, z0 + l * ch + ch / 2]);
    }
  } else { // shrink-wrapped block
    b.box(pick(rng, CARTONS), [w - 0.12, d - 0.12, h], [cx, cy, z0 + h / 2]);
    b.box('wrap', [w - 0.02, d - 0.02, h + 0.04], [cx, cy, z0 + h / 2]);
  }
  return h;
}

/** Selective pallet rack: size [length, depth, height]; params {bays, levels, fill}. */
export function prack(e, m) {
  const [L, D, H] = e.size;
  const { bays = 4, levels = 4, fill = 0.85 } = e.params ?? {};
  const rng = seeded(e.id);
  const b = createBatch();
  const bw = L / bays;
  const pitch = (H - 0.45) / levels;
  for (let i = 0; i <= bays; i++) {
    const x = -L / 2 + i * bw;
    for (const sy of [-1, 1]) b.box('rackFrame', [0.1, 0.08, H], [x, sy * (D / 2 - 0.04), H / 2]);
    for (const z of [0.5, H * 0.5, H - 0.15]) b.box('rackFrame', [0.04, D - 0.1, 0.04], [x, 0, z]);
  }
  for (let l = 0; l < levels; l++) {
    const z = 0.3 + l * pitch;
    for (const sy of [-1, 1]) b.box('rackBeam', [L, 0.06, 0.14], [0, sy * (D / 2 - 0.1), z]);
    for (let i = 0; i < bays; i++) {
      for (const sx of [-1, 1]) {
        if (rng() > fill) continue;
        const cx = -L / 2 + (i + 0.5) * bw + sx * (bw / 4);
        const pw = bw / 2 - 0.12, pd = D - 0.18;
        addPallet(b, cx, 0, z + 0.07, pw, pd);
        addLoad(b, rng, cx, 0, z + 0.07, pw, pd, pitch - 0.3);
      }
    }
  }
  return b.build(e, m);
}

/** Row of floor-staged pallets: size [length, 1.0, maxHeight]; params {count, wrapped}. */
export function palletrow(e, m) {
  const [L, D, H] = e.size;
  const { count = Math.max(1, Math.floor(L / 1.3)) } = e.params ?? {};
  const rng = seeded(e.id);
  const b = createBatch();
  const pitch = L / count;
  for (let i = 0; i < count; i++) {
    const cx = -L / 2 + (i + 0.5) * pitch;
    const w = Math.min(1.2, pitch - 0.12);
    addPallet(b, cx, 0, 0, w, D);
    const h = addLoad(b, rng, cx, 0, 0, w, D, H - 0.14);
    if (rng() < 0.35) b.box('wrap', [w + 0.02, D + 0.02, h + 0.04], [cx, 0, 0.14 + h / 2]);
  }
  return b.build(e, m);
}

/** Roll cage / wire container: size [x, y, z]; params {fill}. */
export function cage(e, m) {
  const [sx, sy, sz] = e.size;
  const rng = seeded(e.id);
  const b = createBatch();
  b.box('rackGrey', [sx, sy, 0.12], [0, 0, 0.12]);
  for (const ix of [-1, 1]) for (const iy of [-1, 1]) b.box('cageWire', [0.04, 0.04, sz - 0.12], [ix * (sx / 2 - 0.02), iy * (sy / 2 - 0.02), 0.12 + (sz - 0.12) / 2]);
  for (const z of [0.55, 1.0, 1.45, sz - 0.03]) {
    for (const iy of [-1, 1]) b.box('cageWire', [sx, 0.02, 0.03], [0, iy * (sy / 2 - 0.02), z]);
    for (const ix of [-1, 1]) b.box('cageWire', [0.02, sy, 0.03], [ix * (sx / 2 - 0.02), 0, z]);
  }
  const n = Math.floor(((e.params?.fill ?? 0.7) * 6));
  for (let i = 0; i < n; i++) {
    const h = 0.3 + rng() * 0.25;
    const lvl = Math.floor(i / 2);
    b.box(pick(rng, CARTONS), [sx * 0.42, sy * 0.42, h], [(i % 2 ? 1 : -1) * sx * 0.22, (rng() - 0.5) * 0.2, 0.18 + lvl * 0.5 + h / 2]);
  }
  return b.build(e, m);
}
