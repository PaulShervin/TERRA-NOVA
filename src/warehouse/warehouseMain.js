import '../ui.css';
import { createEnvironment } from '../Environment.js';
import { createOverlay } from '../Overlay.js';
import { createAlgorithmGuide } from '../guide/AlgorithmGuide.js';
import { createSafetyViz } from '../safety/SafetyViz.js';
import { createRobotPov } from '../robotpov/RobotPov.js';
import { buildWarehouseLayout } from './layout/index.js';
import { extendMaterials } from './materials.js';
import { WAREHOUSE_COMPOSITES } from './models/index.js';
import { createWarehouseFleet } from './fleet/Fleet.js';
import './judge.css';
import { createKpiTracker } from './kpi/kpiTracker.js';
import { createKpiPanel } from './kpi/KpiPanel.js';
import { downloadRunReport } from './kpi/report.js';
import { createDigitalTwinTools } from '../slam/segUi.js';
import { createTour } from './tour/Tour.js';
import { WAREHOUSE_VIEWS, WAREHOUSE_LIGHTING, WAREHOUSE_DECALS } from './config.js';

document.title = 'Robotic Warehouse – 3D Simulation Environment';
document.querySelector('#title h1').textContent = 'Robotic Distribution Warehouse – 3D Simulation';
document.querySelector('#title p').textContent = 'Live AMR fleet · forklifts · robotic palletizing · autonomous 3D mapping';

const env = createEnvironment(document.getElementById('app'), {
  buildLayout: buildWarehouseLayout,
  extendMaterials,
  models: { composites: WAREHOUSE_COMPOSITES },
  createFleet: createWarehouseFleet,
  views: WAREHOUSE_VIEWS,
  lighting: WAREHOUSE_LIGHTING,
  decals: WAREHOUSE_DECALS,
  semView: { pos: [-8, -78, 54], target: [0, 0, 0] },
  cloudRadius: 92,
});
const overlay = createOverlay(env);
const safetyViz = createSafetyViz(env);
const robotPov = createRobotPov(env);
const guide = createAlgorithmGuide(env);
document.getElementById('algo-btn').addEventListener('click', () => guide.toggle());

// Judge-facing features: KPI tracker (observes public fleet/safety state only), KPI panel, run report, guided demo tour.
const kpi = createKpiTracker(env);
const downloadReport = () => downloadRunReport(kpi, { environment: 'warehouse' });
const kpiPanel = createKpiPanel(kpi, { onDownload: downloadReport, mapper: env.mapper });
const setKpiVisible = (on) => { kpiPanel.setVisible(on); const c = document.getElementById('kpi-on'); if (c) c.checked = on; };
let kpiWasOn = false;
const tour = createTour({ env, tracker: kpi, safetyViz, onDownload: downloadReport, onShowKpi: () => setKpiVisible(true),
  // the caption card needs the space the KPI panel uses; the card shows the relevant live numbers instead
  onRunningChange: (on) => { if (on) { kpiWasOn = kpiPanel.isVisible(); kpiPanel.setVisible(false); } else if (kpiWasOn) kpiPanel.setVisible(true); } });

const debugToggles = [
  ['axes', 'World axes'], ['grid', 'Grid (1 m / 5 m)'], ['boxes', 'Bounding boxes'],
  ['labels', 'Category labels'], ['robot', 'Robot + sensor markers'], ['path', 'Nav-path placeholder'],
];

const controls = document.getElementById('controls');
controls.innerHTML = `
  <div>
    <button data-view="isometric">Isometric / Reset</button>
    <button data-view="top">Top-down</button>
    <button data-view="robot">Robot view</button>
  </div>
  <div><b>Robot</b></div>
  <label>Mode <select id="mode"><option value="explore">Autonomous exploration (mapping)</option><option value="patrol">Patrol loop</option><option value="idle">Stopped</option></select></label>
  <label>Sim speed <select id="simspeed"><option value="1">1x</option><option value="2">2x</option><option value="4">4x</option><option value="8">8x</option></select></label>
  <label><input type="checkbox" id="follow"> Chase camera</label>
  <label>Robot speed <input type="range" id="speed" min="0.4" max="2.0" step="0.1" value="1.2" style="vertical-align:middle;width:100px"> <span id="speed-val">1.2</span> m/s</label>
  <div style="margin-top:4px"><button id="resetmap">Reset map &amp; restart</button></div>
  <div><b>Map</b></div>
  <label><input type="checkbox" id="mapmain" checked> Show map points in main view</label>
  <label>Colour <select id="mapcolor"><option value="height">Height</option><option value="semantic">Semantic class</option></select></label>
  <div><b>Overlays</b></div>
  <label><input type="checkbox" id="callouts" checked> Zone &amp; robot callouts</label>
  <label><input type="checkbox" id="scan" checked> LiDAR sweep visualisation</label>
  <div><b>Dynamic obstacles</b></div>
  <label><input type="checkbox" id="avoid-viz" checked> Avoidance overlay (arrows, zones)</label>
  <label><input type="checkbox" id="avoid-on" checked> Safety layer (3 s prediction, slow / stop)</label>
  <label><input type="checkbox" id="avoid-filter" checked> Filter movers out of static map</label>
  <div><b>Judge tools</b></div>
  <label><input type="checkbox" id="kpi-on"> KPI dashboard (live metrics)</label>
  <div><button id="tour-start">Demo tour</button><button id="report-dl">Download run report</button></div>
  <div><b>Debug layer</b></div>
  ${debugToggles.map(([k, l]) => `<label><input type="checkbox" data-debug="${k}"> ${l}</label>`).join('')}
  <div><b>Rendering</b></div>
  <label><input type="checkbox" id="semantic"> Semantic colours (main view)</label>
  <label><input type="checkbox" id="ao"> Ambient occlusion (GTAO)</label>
  <label><input type="checkbox" id="roof"> Roof (ceiling + beams)</label>
  <div><b>ML Segmentation &amp; Hardware</b></div>
  <label>Method <select id="segmethod"><option value="ml">ML Neural Net (VoxelSegNet)</option><option value="geo">Geometric PCA (Baseline)</option></select></label>
  <div style="margin-top:4px"><button id="run-seg">Segment current map</button></div>
  <div style="margin-top:4px"><button id="save-base">Save baseline</button> <button id="diff-base">Detect changes</button></div>
  <div style="margin-top:4px"><button id="spatial-q">Spatial query (6 m)</button> <button id="fuse-rgb">LiDAR+RGB fusion</button></div>
  <pre id="seg-result" style="margin:4px 0 0;font-size:11px;line-height:1.35;white-space:pre-wrap;color:#93c5fd"></pre>
  <div style="margin-top:6px"><button id="export">Export layout JSON</button></div>
  <div id="readout"></div>`;

document.getElementById('controls-toggle').addEventListener('click', () => { controls.hidden = !controls.hidden; });
controls.addEventListener('click', (ev) => {
  const view = ev.target.dataset?.view;
  if (view) env.cameraRig.setView(view);
});
controls.addEventListener('input', (ev) => { if (ev.target.id === 'speed') ev.target.dispatchEvent(new Event('change', { bubbles: true })); });
controls.addEventListener('change', (ev) => {
  const t = ev.target;
  if (t.dataset?.debug) env.debug.setPart(t.dataset.debug, t.checked);
  if (t.id === 'semantic') env.setSemantic(t.checked);
  if (t.id === 'ao') env.setAO(t.checked);
  if (t.id === 'roof') env.setRoof(t.checked);
  if (t.id === 'mode') env.mapper.setMode(t.value);
  if (t.id === 'simspeed') env.mapper.setSimSpeed(Number(t.value));
  if (t.id === 'mapmain') env.setMapVisible(t.checked);
  if (t.id === 'mapcolor') env.mapper.cloud.setColorMode(t.value);
  if (t.id === 'follow') env.setFollow(t.checked);
  if (t.id === 'speed') { env.driver.setSpeed(Number(t.value)); document.getElementById('speed-val').textContent = t.value; }
  if (t.id === 'avoid-viz') safetyViz.setVisible(t.checked);
  if (t.id === 'avoid-on') env.mapper.safety.state.enabled = t.checked;
  if (t.id === 'avoid-filter') env.mapper.safety.state.filter = t.checked;
  if (t.id === 'kpi-on') kpiPanel.setVisible(t.checked);
  if (t.id === 'callouts') overlay.setVisible(t.checked);
  if (t.id === 'scan') env.setOverlay(t.checked);
});
document.getElementById('tour-start').addEventListener('click', () => tour.start());
document.getElementById('report-dl').addEventListener('click', downloadReport);
const twin = createDigitalTwinTools(env.mapper, () => env.driver.pose);
const segOut = (res) => { document.getElementById('seg-result').textContent = res.text; };
document.getElementById('resetmap').addEventListener('click', () => env.mapper.reset());
document.getElementById('run-seg').addEventListener('click', () => segOut(twin.segment(document.getElementById('segmethod').value)));
document.getElementById('save-base').addEventListener('click', () => segOut(twin.saveBaseline()));
document.getElementById('diff-base').addEventListener('click', () => segOut(twin.detectChanges()));
document.getElementById('spatial-q').addEventListener('click', () => segOut(twin.queryNearRobot(6)));
document.getElementById('fuse-rgb').addEventListener('click', () => segOut(twin.fuseCamera()));
document.getElementById('export').addEventListener('click', () => {
  const blob = new Blob([JSON.stringify(env.layout, null, 2)], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'environment.json';
  a.click();
  URL.revokeObjectURL(a.href);
});

const readout = document.getElementById('readout');
setInterval(() => {
  const [x, y, z] = env.getCameraRos();
  readout.textContent = `cam (ROS) x ${x.toFixed(1)} y ${y.toFixed(1)} z ${z.toFixed(1)} m\n`
    + `${env.stats.fps.toFixed(0)} fps · ${env.stats.calls} draw calls`;
}, 500);

window.addEventListener('keydown', (e) => { if (e.key === 'r' || e.key === 'R') env.cameraRig.reset(); });
window.__tour = tour; window.__kpi = kpi; window.__setKpi = setKpiVisible; // dev / test hooks
window.__pov = robotPov;
window.__env = env; // handy for console inspection during development
