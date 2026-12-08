// Browser check for the warehouse demo tour + KPI dashboard: screenshots, console errors, Esc handling, report generation.
// Usage: node scripts/smoke-judge.mjs [url] [outDir]   (env STEPS=1,2,3 -> preview only those 0-based tour steps)
import puppeteer from 'puppeteer-core';
import { mkdirSync, writeFileSync } from 'node:fs';
const only = process.env.STEPS?.split(',').map(Number);
const url = process.argv[2] ?? 'http://localhost:5199/?env=warehouse';
const out = process.argv[3] ?? 'screenshots/warehouse';
mkdirSync(out, { recursive: true });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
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
await sleep(6000);
const shot = async (name, wait = 1500) => { await sleep(wait); await page.screenshot({ path: `${out}/${name}.png` }); console.log('shot', name); };

// KPI panel (with Controls open to check overlap)
await page.evaluate(() => { window.__env.mapper.setSimSpeed(8); window.__setKpi(true); });
await page.click('#controls-toggle');
await sleep(only ? 4000 : 25000);
await shot('judge_kpi_panel');
console.log('kpi', JSON.stringify(await page.evaluate(() => window.__kpi.snapshot())));
await page.click('#controls-toggle');
await page.evaluate(() => window.__env.mapper.setSimSpeed(1));

// tour step previews
await page.evaluate(() => window.__tour.start());
const ids = ['overview', 'docks', 'handoff', 'racks', 'sorter', 'palletizer', 'robot-eye', 'chase'];
for (let i = 0; i < ids.length; i++) {
  if (only && !only.includes(i)) continue;
  await page.evaluate((k) => window.__tour.goto(k), i);
  await sleep(9000); // let the camera glide settle
  await page.screenshot({ path: `${out}/judge_tour_${String(i + 1).padStart(2, '0')}_${ids[i]}.png` });
  console.log('tour', ids[i], await page.evaluate(() => document.querySelector('#tour-card .tl')?.textContent));
}
if (only) { console.log(errors.length ? errors.slice(0, 12).join(' | ') : 'no console errors'); await browser.close(); process.exit(0); }
// real avoidance step: wait for a natural conflict
await page.evaluate(() => window.__tour.goto(8));
const t0 = Date.now();
let seen = null;
while (Date.now() - t0 < 110000 && !seen) {
  await sleep(1500);
  seen = await page.evaluate(() => { const S = window.__env.mapper.safety.state; return S.level !== 'clear' ? { level: S.level, id: S.threat?.track.id } : null; });
}
console.log('avoidance seen', JSON.stringify(seen), `after ${((Date.now() - t0) / 1000).toFixed(0)} s wall`, await page.evaluate(() => document.querySelector('#tour-card .tl')?.textContent));
await shot('judge_tour_09_avoidance', 800);
await page.evaluate(() => window.__tour.goto(9));
await shot('judge_tour_10_summary', 7000);
await page.keyboard.press('Escape');
await sleep(800);
console.log('after Esc running =', await page.evaluate(() => window.__tour.isRunning()));
await shot('judge_after_esc', 500);
console.log('events', JSON.stringify(await page.evaluate(() => window.__kpi.events())).slice(0, 1500));
const rep = await page.evaluate(async () => { const m = await import('/src/warehouse/kpi/report.js'); const r = m.buildReport(window.__kpi, { environment: 'warehouse' }); return { json: JSON.stringify(r).length, html: m.reportToHtml(r) }; });
console.log('report json bytes', rep.json, 'html bytes', rep.html.length);
writeFileSync(`${out}/judge_run_report_sample.html`, rep.html);
console.log('final', JSON.stringify(await page.evaluate(() => window.__kpi.snapshot())));
console.log(errors.length ? errors.slice(0, 12).join('\n') : 'no console errors');
await browser.close();
