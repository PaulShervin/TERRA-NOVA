import { prack, palletrow, cage } from './storage.js';
import { dockdoor } from './docks.js';
import { charger, wrapper, packstation, chute, rollconv, armcell, office } from './stations.js';
import { forkliftComposite, amrComposite } from './vehicles.js';

/** Composite model registry merged into the shared object builder (see models/IndustrialObjects.js). */
export const WAREHOUSE_COMPOSITES = {
  prack, palletrow, cage, dockdoor, charger, wrapper, packstation, chute, rollconv, armcell, office,
  forklift: forkliftComposite, amr: amrComposite,
};
