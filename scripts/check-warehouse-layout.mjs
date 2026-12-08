// Imports the warehouse layout in Node and prints object counts + any construction errors.
import { buildWarehouseLayout } from '../src/warehouse/layout/index.js';
const L = buildWarehouseLayout();
const byCat = {};
for (const o of L.objects) byCat[o.category] = (byCat[o.category] ?? 0) + 1;
console.log('objects', L.objects.length, byCat);
