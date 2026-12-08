// Screenshots the dashboard stage for each environment (checks the sensor-view column sits BESIDE the 3D view).
import puppeteer from 'puppeteer-core';
const port = process.argv[2] ?? '5311';
const b = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
for (const [name, q] of [['warehouse', '?env=warehouse'], ['industrial', ''], ['cave', '?env=cave']]) {
  const p = await b.newPage(); await p.setViewport({ width: 1600, height: 1000 });
  const errs = []; p.on('pageerror', (e) => errs.push(e.message));
  await p.goto(`http://localhost:${port}/${q}`, { waitUntil: 'load', timeout: 120000 }); await new Promise((r) => setTimeout(r, name === 'cave' ? 12000 : 7000));
  await p.evaluate(() => { document.getElementById('stage').scrollIntoView({ block: 'start', behavior: 'instant' }); window.scrollBy(0, -70); });
  await new Promise((r) => setTimeout(r, 2500));
  await p.screenshot({ path: `screenshots/layout_${name}.png` });
  console.log(name, errs.length ? errs.slice(0, 3).join('|') : 'no errors'); await p.close();
}
await b.close();
