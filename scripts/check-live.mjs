// Opens the deployed site (industrial + ?env=cave) in headless Chrome and reports console errors. Usage: node scripts/check-live.mjs
import puppeteer from 'puppeteer-core';
const b = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
for (const url of ['https://terra-nova-sim.onrender.com/', 'https://terra-nova-sim.onrender.com/?env=cave']) {
  const p = await b.newPage(); const errs = [];
  p.on('pageerror', (e) => errs.push(e.message)); p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
  await p.setViewport({ width: 1300, height: 800 }); await p.goto(url, { waitUntil: 'load', timeout: 90000 });
  await new Promise((r) => setTimeout(r, url.includes('cave') ? 14000 : 6000));
  const info = await p.evaluate(() => ({ title: document.title, canvas: !!document.querySelector('canvas'), envSelect: document.querySelector('#env-switch select')?.value ?? null }));
  console.log(url, JSON.stringify(info), errs.length ? 'ERRORS: ' + errs.slice(0, 3).join(' | ') : 'no console errors');
  await p.screenshot({ path: 'screenshots/live_' + (url.includes('cave') ? 'cave' : 'industrial') + '.png' }); await p.close();
}
await b.close();
