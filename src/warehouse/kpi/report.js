// Run report: JSON (machine readable) + a small self-contained HTML summary of the session's KPIs and safety events.
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (v, suffix = '') => (v == null ? 'n/a' : `${v}${suffix}`);

export function buildReport(tracker, extra = {}) {
  const k = tracker.snapshot();
  return {
    report: 'Robotic warehouse simulation - run report',
    generatedAt: new Date().toISOString(),
    notes: [
      'Counts are derived by observing public simulator state; the fleet and safety source are unmodified.',
      'Parcels = crossings of a sort gate on the sorter loop; cartons = carton meshes placed by the palletizing arms.',
      'Safety state is sampled on every 5 Hz LiDAR scan, in simulation time. An event (episode) ends after 1.5 s of continuous clear; slow = episode peaked at slow, stop = peaked at stop. Raw level changes are in safetyTransitions.',
    ],
    ...extra,
    kpis: k,
    safetyEvents: tracker.events(),
    safetyTransitions: tracker.transitions(),
  };
}

export function reportToHtml(r) {
  const k = r.kpis, t = k.throughput, f = k.fleet, m = k.mapping, s = k.safety;
  const row = (a, b) => `<tr><td>${esc(a)}</td><td><b>${esc(b)}</b></td></tr>`;
  const evRows = r.safetyEvents.map((e) => `<tr><td>${e.startSimTime}</td><td>${e.ongoing ? 'ongoing' : fmt(e.durationS)}</td><td><b>${e.peak}</b></td><td>${esc(e.object)}</td><td>${esc(e.reason)}</td><td>${fmt(e.ttc)}</td></tr>`).join('')
    || '<tr><td colspan="6">No slow / stop events recorded in this session.</td></tr>';
  return `<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Warehouse run report</title>
<style>body{font:15px/1.5 system-ui,Segoe UI,sans-serif;background:#0b0e12;color:#e8eef6;max-width:980px;margin:24px auto;padding:0 18px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:16px;color:#9ec4ff;border-bottom:1px solid #2a4570;padding-bottom:4px;margin-top:26px}
.muted{color:#9fb0c4;font-size:13px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:12px 0}
.card{background:#0c1830;border:1px solid #24406f;border-radius:8px;padding:10px 12px}.card span{display:block;font-size:26px;font-weight:700;color:#fff}
table{border-collapse:collapse;width:100%;font-size:13.5px}td,th{border:1px solid #24406f;padding:4px 8px;text-align:left}th{background:#12223f}</style></head><body>
<h1>Robotic warehouse - run report</h1>
<div class="muted">Generated ${esc(r.generatedAt)} &middot; simulated session time ${k.simSeconds} s</div>
<div class="grid">
<div class="card"><span>${fmt(m.coveragePct, ' %')}</span>map coverage</div>
<div class="card"><span>${fmt(m.distanceM, ' m')}</span>robot distance</div>
<div class="card"><span>${fmt(f.utilisationPct, ' %')}</span>fleet utilisation</div>
<div class="card"><span>${s.slowEvents} / ${s.stopEvents}</span>slow / stop events</div>
</div>
<h2>Throughput</h2><table>
${row('Pallets moved by forklifts', t.palletsMovedByForklifts)}${row('AMR totes delivered', t.amrTotesDelivered)}
${row('Parcels through sort gate', t.parcelsThroughSortGate)}${row('Cartons palletized', fmt(t.cartonsPalletized))}${row('Pallets completed (12 cartons)', fmt(t.palletsBuilt))}
${row('Trucks at dock now', `${t.trucksDockedNow} of ${t.trucksTotal}`)}${row('Truck dock arrivals', t.dockArrivals)}</table>
<h2>Fleet</h2><table>
${row('Vehicles tracked (AMR + forklift)', f.vehicles)}${row('Utilisation (driving + handling)', `${f.utilisationPct} %`)}
${row('Driving / handling / waiting', `${f.drivingPct} % / ${f.handlingPct} % / ${f.waitingPct} %`)}</table>
<h2>Mapping robot</h2><table>
${row('State', m.state)}${row('Coverage', `${m.coveragePct} %`)}${row('Distance travelled', `${m.distanceM} m`)}${row('LiDAR scans', m.scans)}${row('Map points', m.points)}${row('Frontiers', m.frontiers)}</table>
<h2>Safety layer</h2><table>
${row('Safety episodes (debounced)', s.encounters)}${row('Slow events', s.slowEvents)}${row('Stop events', s.stopEvents)}
${row('Time clear / slow / stop', `${s.timeSeconds.clear} s / ${s.timeSeconds.slow} s / ${s.timeSeconds.stop} s (${s.timePct.clear} % / ${s.timePct.slow} % / ${s.timePct.stop} %)`)}</table>
<h2>Safety events (sim time)</h2>
<table><tr><th>start (sim s)</th><th>duration (s)</th><th>peak</th><th>object</th><th>reason</th><th>TTC (s)</th></tr>${evRows}</table>
<h2>Notes</h2><ul class="muted">${r.notes.map((n) => `<li>${esc(n)}</li>`).join('')}</ul>
</body></html>`;
}

function saveBlob(name, text, type) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], { type }));
  a.download = name;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

export function downloadRunReport(tracker, extra) {
  const r = buildReport(tracker, extra);
  const stamp = r.generatedAt.replace(/[:.]/g, '-').slice(0, 19);
  saveBlob(`warehouse-run-report-${stamp}.json`, JSON.stringify(r, null, 2), 'application/json');
  setTimeout(() => saveBlob(`warehouse-run-report-${stamp}.html`, reportToHtml(r), 'text/html'), 250);
  return r;
}
