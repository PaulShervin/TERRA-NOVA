// Headless stand-ins for browser-only APIs so Three.js-based material factories can run under Node.
const deepStub = () => new Proxy(function () {}, {
  get: (_t, k) => (k === Symbol.toPrimitive ? () => 0 : deepStub()),
  apply: () => deepStub(),
  set: () => true,
});

export function installDomStub() {
  globalThis.document ??= { createElement: () => ({ width: 0, height: 0, getContext: () => deepStub() }) };
}

/** Returns the full material table of the warehouse scene (core + warehouse extensions). */
export async function buildMaterialTable() {
  installDomStub();
  const { createMaterials } = await import('../../src/core/materials.js');
  const { extendMaterials } = await import('../../src/warehouse/materials.js');
  const m = createMaterials();
  extendMaterials(m);
  return m;
}
