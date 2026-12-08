// Fast-forwards the warehouse sim (no rendering) until the safety layer reacts, then screenshots the moment.
import puppeteer from 'puppeteer-core';
const out = 'screenshots/warehouse';
const b = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const p = await b.newPage(); await p.setViewport({ width: 1500, height: 900 });
const errs = []; p.on('pageerror', (e) => errs.push(e.message)); p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
await p.goto('http://localhost:5199/?env=warehouse', { waitUntil: 'load', timeout: 120000 });
await new Promise((r) => setTimeout(r, 5000));
let ev = null;
for (let i = 0; i < 40 && !ev; i++) {
  ev = await p.evaluate(() => {
    const m = window.__env.mapper;
    for (let k = 0; k < 120; k++) { m.advance(0.25); const S = m.safety.state; if (S.level !== 'clear' && S.threat?.track?.state === 'moving') return { level: S.level, why: S.threat.why, id: S.threat.track.id, t: m.simTime }; }
    return null;
  });
}
console.log('event', JSON.stringify(ev));
if (ev) {
  await p.evaluate(() => { window.__env.mapper.setSimSpeed(1); const q = window.__env.driver.pose; const c = window.__env.camera; c.fov = 50; c.updateProjectionMatrix(); c.position.set(q.x - 7, 8, -(q.y - 7)); window.__env.cameraRig.controls.target.set(q.x + 1, 0.5, -q.y); window.__env.cameraRig.controls.update(); });
  await new Promise((r) => setTimeout(r, 1500));
  await p.screenshot({ path: `${out}/11_avoidance.png` });
}
console.log(errs.length ? errs.slice(0, 5).join('\n') : 'no console errors');
await b.close();
