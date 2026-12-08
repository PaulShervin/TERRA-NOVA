// Headless smoke test for ?env=warehouse: console errors + screenshots of several viewpoints.
// Usage: node scripts/smoke-warehouse.mjs [url] [outDir]
import puppeteer from 'puppeteer-core';
import { mkdirSync } from 'node:fs';
const url = process.argv[2] ?? 'http://localhost:5199/?env=warehouse';
const out = process.argv[3] ?? 'screenshots/warehouse';
mkdirSync(out, { recursive: true });
const browser = await puppeteer.launch({
  executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless: 'new', args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'],
});
const page = await browser.newPage();
await page.setViewport({ width: 1500, height: 900 });
const errors = [];
page.on('console', (m) => { if (['error', 'warning'].includes(m.type())) errors.push(`${m.type()}: ${m.text()}`); });
page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
await page.goto(url, { waitUntil: 'load', timeout: 120000 });
await new Promise((r) => setTimeout(r, 6000));
const shot = async (name, wait = 1500) => { await new Promise((r) => setTimeout(r, wait)); await page.screenshot({ path: `${out}/${name}.png` }); };
const cam = (pos, target, fov = 50) => page.evaluate((p, t, f) => {
  const e = window.__env; const c = e.camera; c.fov = f; c.updateProjectionMatrix();
  c.position.set(p[0], p[2], -p[1]); e.cameraRig.controls.target.set(t[0], t[2], -t[1]); e.cameraRig.controls.update();
}, pos, target, fov);
await shot('01_iso', 2500);
await page.evaluate(() => window.__env.cameraRig.setView('top')); await shot('02_top');
await page.evaluate(() => window.__env.cameraRig.setView('robot')); await shot('03_robot');
await cam([-6, -9, 6], [-22, -22, 1.5]); await shot('04_receiving_docks');
await cam([14, -6, 8], [20, 0, 2]); await shot('05_sorter');
await cam([-30, 2, 4], [-14, 2, 3]); await shot('06_rack_aisle');
await cam([24, -2, 6], [32, -7, 1.2]); await shot('07_palletizer');
await cam([-22, 12, 9], [-31, 19, 2]); await shot('08_cold_room');
await cam([8, 10, 10], [20, 20, 4]); await shot('09_mezzanine');
await page.evaluate(() => window.__env.cameraRig.reset()); await page.evaluate(() => window.__env.setSemantic(true)); await shot('10_semantic');
// avoidance demo: run the sim at 4x until the safety layer reports a conflict (or 90 s pass), then capture it
await page.evaluate(() => { window.__env.setSemantic(false); window.__env.cameraRig.reset(); window.__env.mapper.setSimSpeed(4); });
let caught = null;
for (let i = 0; i < 60 && !caught; i++) {
  await new Promise((r) => setTimeout(r, 1500));
  caught = await page.evaluate(() => { const S = window.__env.mapper.safety.state; return S.level !== 'clear' ? { level: S.level, why: S.threat?.why, id: S.threat?.track.id } : null; });
}
console.log('avoidance event', JSON.stringify(caught));
if (caught) {
  await page.evaluate(() => { const p = window.__env.driver.pose; window.__env.setFollow(false); const c = window.__env.camera; c.position.set(p.x - 6, 9, -(p.y - 9)); window.__env.cameraRig.controls.target.set(p.x, 0.5, -p.y); window.__env.cameraRig.controls.update(); });
  await shot('11_avoidance', 400);
}
console.log('stats', JSON.stringify(await page.evaluate(() => window.__env.stats)));
console.log(errors.length ? errors.slice(0, 12).join('\n') : 'no console errors');
await browser.close();
