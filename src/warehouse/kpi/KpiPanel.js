// HUD panel with the live KPIs (refreshed 2x / s). Pure view of kpiTracker.snapshot().
import { runLiveSegmentation } from '../../slam/segUi.js';

const bar = (pct, cls = '') => `<i class="kbar ${cls}"><b style="width:${Math.max(0, Math.min(100, pct))}%"></b></i>`;
const na = (v, s = '') => (v == null ? 'n/a' : `${v}${s}`);

export function createKpiPanel(tracker, { onDownload, mapper = null }) {
  const el = document.createElement('aside');
  el.id = 'kpi-panel';
  el.className = 'panel';
  el.hidden = true;
  document.body.appendChild(el);
  el.addEventListener('click', (e) => { if (e.target.closest('[data-kpi-dl]')) onDownload(); });
  let lastSegAt = 0, lastSeg = null;

  function render() {
    const k = tracker.snapshot(), t = k.throughput, f = k.fleet, m = k.mapping, s = k.safety;
    if (mapper && performance.now() - lastSegAt > 3000) {
      lastSegAt = performance.now();
      const res = runLiveSegmentation(mapper, { method: 'ml' });
      if (res.ok) lastSeg = res;
    }
    const segHtml = lastSeg
      ? `<div class="ksec">ML Segmentation (VoxelSegNet) <b>${(lastSeg.ev.accuracy * 100).toFixed(1)}% acc</b></div>
         <div class="kmini">mIoU ${(lastSeg.ev.meanIoU * 100).toFixed(1)}% &middot; infer ${lastSeg.metrics.inferMs.toFixed(1)} ms &middot; ${lastSeg.metrics.throughputHz} Hz &middot; ${lastSeg.metrics.points} pts</div>`
      : `<div class="ksec">ML Segmentation (VoxelSegNet)</div><div class="kmini">collecting initial map points…</div>`;
    el.innerHTML = `<h3>Warehouse KPIs <small>sim ${k.simSeconds.toFixed(0)} s</small></h3>
      <div class="ksec">Throughput</div>
      <div class="kgrid">
        <div><span>${t.palletsMovedByForklifts}</span>pallets moved<br>(forklifts)</div>
        <div><span>${t.amrTotesDelivered}</span>AMR totes<br>delivered</div>
        <div><span>${t.parcelsThroughSortGate}</span>parcels<br>sorted</div>
        <div><span>${na(t.cartonsPalletized)}</span>cartons<br>palletized</div>
        <div><span>${t.trucksDockedNow}/${t.trucksTotal}</span>trucks docked<br>(${t.dockArrivals} arrivals)</div>
        <div><span>${na(t.palletsBuilt)}</span>pallets<br>completed</div>
      </div>
      <div class="ksec">Fleet utilisation <b>${f.utilisationPct.toFixed(0)} %</b></div>
      ${bar(f.utilisationPct)}
      <div class="kmini">${f.vehicles} AMR + forklifts: driving ${f.drivingPct.toFixed(0)} % &middot; handling ${f.handlingPct.toFixed(0)} % &middot; waiting ${f.waitingPct.toFixed(0)} %</div>
      <div class="ksec">Mapping robot <b>${m.coveragePct.toFixed(1)} % covered</b></div>
      ${bar(m.coveragePct, 'cov')}
      <div class="kmini">${m.distanceM.toFixed(0)} m travelled &middot; ${m.state} &middot; ${m.scans} scans</div>
      <div class="ksec">Safety layer <span class="pill ${s.level}">${s.level.toUpperCase()}</span></div>
      <div class="kmini"><b>${s.slowEvents}</b> slow &middot; <b>${s.stopEvents}</b> stop events (${s.encounters} encounters)</div>
      <div class="kmini">time clear ${s.timeSeconds.clear.toFixed(0)} s &middot; slow ${s.timeSeconds.slow.toFixed(0)} s &middot; stop ${s.timeSeconds.stop.toFixed(0)} s</div>
      ${segHtml}
      <button data-kpi-dl>Download run report</button>`;
  }
  let timer = 0;
  const api = {
    setVisible(on) {
      el.hidden = !on;
      clearInterval(timer);
      if (on) { render(); timer = setInterval(render, 500); }
    },
    isVisible: () => !el.hidden,
    dispose() { clearInterval(timer); el.remove(); },
  };
  return api;
}
