// Application entry. Picks the environment from the URL (?env=cave) and loads it. The existing industrial
// facility (src/main.js) is imported UNCHANGED when ?env is absent / "industrial"; the cave lives in src/cave/.
import './envSwitch.css';
import './theme-light.css'; // light dashboard skin; selectors are specificity-boosted so import order does not matter
import './dashboard.css'; // dashboard layout (header, KPI row, simulation card, side column)
import './theme-palette.css'; // tinted light palettes, loaded last so they override the base light tokens

const params = new URLSearchParams(window.location.search);
document.documentElement.dataset.theme = params.get('theme') || 'slate'; // see theme-palette.css
const requested = params.get('env');
const env = requested === 'cave' || requested === 'warehouse' ? requested : 'industrial';

const sw = document.createElement('div');
sw.id = 'env-switch';
sw.innerHTML = `<label>Environment
  <select id="env-select">
    <option value="industrial">Industrial facility</option>
    <option value="warehouse">Robotic warehouse (fleet + AMRs)</option>
    <option value="cave">Underground cave (GPS-denied SLAM)</option>
  </select></label>`;
document.body.appendChild(sw);
const select = sw.querySelector('select');
select.value = env;
select.addEventListener('change', () => {
  const url = new URL(window.location.href);
  if (select.value === 'industrial') url.searchParams.delete('env'); else url.searchParams.set('env', select.value);
  window.location.href = url.toString(); // full reload keeps the two environments completely independent
});

if (env === 'cave') await import('./cave/caveMain.js');
else if (env === 'warehouse') await import('./warehouse/warehouseMain.js');
else await import('./main.js');
(await import('./dashboard.js')).createDashboard(); // header / KPI row / side column, after the environment has created its panels
