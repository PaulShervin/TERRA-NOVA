// Extra materials for the warehouse scene (added on top of core/materials.js).
import * as THREE from 'three';
import { concreteTexture } from '../core/textures.js';
import { applyTriplanar } from '../core/triplanar.js';

const std = (o) => new THREE.MeshStandardMaterial(o);
const paint = (color) => std({ color, roughness: 0.8, polygonOffset: true, polygonOffsetFactor: -2 });
const glow = (color, emissive, k = 1.6) => new THREE.MeshStandardMaterial({ color, emissive, emissiveIntensity: k });

export function extendMaterials(m) {
  const floorTex = concreteTexture({ base: [150, 150, 146], seed: 21, joints: true, cracks: 3, stains: 0.5, contrast: 0.7 });
  Object.assign(m, {
    floorWH: applyTriplanar(std({ map: floorTex, roughness: 0.55, metalness: 0.05 }), { tile: 4, bump: 0.12 }),
    cladding: std({ color: '#a7b0b6', roughness: 0.6, metalness: 0.35 }),
    columnBlue: std({ color: '#31527f', roughness: 0.6, metalness: 0.4 }),
    asphalt: std({ color: '#2a2c2f', roughness: 0.96 }),
    pathWhite: paint('#b9b9b3'),
    pathGreen: paint('#1f9d55'),
    pathRed: paint('#c0392b'),
    pathBlue: paint('#2d6fd1'),
    // storage
    pallet: std({ color: '#b78a54', roughness: 0.9 }),
    carton1: std({ color: '#b98d5c', roughness: 0.9 }),
    carton2: std({ color: '#c9a06a', roughness: 0.9 }),
    carton3: std({ color: '#9d7648', roughness: 0.9 }),
    cartonWhite: std({ color: '#dcdcd6', roughness: 0.85 }),
    wrap: std({ color: '#cfe3ee', roughness: 0.15, metalness: 0.1, transparent: true, opacity: 0.38, depthWrite: false }),
    rackFrame: std({ color: '#1d4f9f', roughness: 0.5, metalness: 0.5 }),
    rackBeam: std({ color: '#e8701a', roughness: 0.5, metalness: 0.5 }),
    rackGrey: std({ color: '#7d878f', roughness: 0.5, metalness: 0.6 }),
    coldWall: std({ color: '#bcd7e6', roughness: 0.6 }),
    curtain: std({ color: '#bfe4f2', roughness: 0.2, transparent: true, opacity: 0.35, depthWrite: false, side: THREE.DoubleSide }),
    glass: std({ color: '#9fd3e6', roughness: 0.08, metalness: 0.2, transparent: true, opacity: 0.28, depthWrite: false }),
    officeWall: std({ color: '#d7dcdf', roughness: 0.7 }),
    desk: std({ color: '#7a5f43', roughness: 0.7 }),
    screen: glow('#0a1a2a', '#3aa0ff', 0.9),
    // docks + trucks
    dockDoor: std({ color: '#8f9ba5', roughness: 0.45, metalness: 0.7 }),
    dockFrame: std({ color: '#d8a712', roughness: 0.6 }),
    bumper: std({ color: '#141516', roughness: 0.95 }),
    signGreen: glow('#10401f', '#22d160'),
    signRed: glow('#401010', '#ff3b30'),
    signBlue: std({ color: '#1b57b8', roughness: 0.5 }),
    truckWhite: std({ color: '#e6eaed', roughness: 0.5, metalness: 0.2 }),
    truckBlue: std({ color: '#1f58a8', roughness: 0.45, metalness: 0.4 }),
    truckRed: std({ color: '#b02a22', roughness: 0.45, metalness: 0.4 }),
    tyre: std({ color: '#0e0f10', roughness: 0.95 }),
    // vehicles / robots / people
    forkOrange: std({ color: '#ee7d00', roughness: 0.5, metalness: 0.35 }),
    amrBlue: std({ color: '#2b7bf0', roughness: 0.4, metalness: 0.3 }),
    amrWhite: std({ color: '#eef1f4', roughness: 0.4, metalness: 0.2 }),
    ledGreen: glow('#0f3a1c', '#2dff72', 2.2),
    ledAmber: glow('#3a2a05', '#ffb020', 2.0),
    ledCyan: glow('#052a33', '#4cc9f0', 2.0),
    flag: std({ color: '#ff6a00', roughness: 0.6, side: THREE.DoubleSide }),
    armOrange: std({ color: '#f0641e', roughness: 0.4, metalness: 0.4 }),
    armGrey: std({ color: '#cfd5da', roughness: 0.35, metalness: 0.5 }),
    hiVis: std({ color: '#c8f01e', roughness: 0.7 }),
    skin: std({ color: '#c98f68', roughness: 0.8 }),
    navy: std({ color: '#1f2c3d', roughness: 0.8 }),
    helmet: std({ color: '#f2f2f0', roughness: 0.5 }),
    parcel: std({ color: '#ffffff', roughness: 0.85 }),
    cageWire: std({ color: '#8d979e', roughness: 0.5, metalness: 0.7 }),
    duct: std({ color: '#5c656b', roughness: 0.75, metalness: 0.25 }),
  });
  m._textures.push(floorTex);
  return m;
}
