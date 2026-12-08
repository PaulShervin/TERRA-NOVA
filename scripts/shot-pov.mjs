// Screenshots the Robot POV mode (warehouse by default). Usage: node scripts/shot-pov.mjs [port] [env]
import puppeteer from 'puppeteer-core';
const port = process.argv[2] ?? '5311', env = process.argv[3] ?? 'warehouse';
const b = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const p = await b.newPage(); await p.setViewport({ width: 1600, height: 1000 });
const errs = []; p.on('pageerror', (e) => errs.push(e.message)); p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
await p.goto(`http://localhost:${port}/?env=${env}`, { waitUntil: 'load', timeout: 120000 });
await new Promise((r) => setTimeout(r, 6000));
// fast-forward (no rendering) until a mover is tracked near the robot, so the shot shows boxes / arrows
const info = await p.evaluate(() => { const e = window.__env, m = e.mapper; m.advance(60);
  const f = e.fleet.agents.find((a) => a.id === 'fork_recv'); m.setMode('idle');
  e.driver.teleport(f.state.x + 7, f.state.y, Math.PI); m.advance(1.2);
  return { forklift: [f.state.x, f.state.y].map((n) => +n.toFixed(1)), level: m.safety.state.level, tracks: m.safety.state.tracks.length }; });
console.log('advance', JSON.stringify(info));
await p.evaluate(() => { document.getElementById('stage').scrollIntoView({ block: 'start', behavior: 'instant' }); window.scrollBy(0, -70); window.__pov.enter(); });
await new Promise((r) => setTimeout(r, 2500));
await p.screenshot({ path: `screenshots/warehouse/12_robot_pov${env === 'warehouse' ? '' : '_' + env}.png` });
console.log(errs.length ? errs.slice(0, 5).join('\n') : 'no console errors');
await p.evaluate(() => window.__pov.exit()); await new Promise((r) => setTimeout(r, 800));
console.log('after exit povOn=', await p.evaluate(() => window.__pov.isOn()), 'camera fov', await p.evaluate(() => window.__env.camera.fov));
await b.close();
