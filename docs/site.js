'use strict';

(() => {
  const byId = (id) => document.getElementById(id);
  const controllerLabels = {
    team_baseline: 'Team baseline',
    camera_tracking_no_attitude: 'New objective · yaw-only',
    camera_tracking: 'New objective · attitude-aware'
  };
  const informationLabels = {
    current_state_cv: 'Current-state CV',
    delayed_state_cv: 'Delayed-state CV',
    shared_ctrv: 'Shared CTRV prediction',
    perfect_lookahead: 'Perfect lookahead (oracle)'
  };
  const routeLabels = { team_route: 'Team route', smooth_lane_change: 'Smooth lane change' };
  const order = { team_baseline: 0, camera_tracking_no_attitude: 1, camera_tracking: 2 };
  let records = [];

  function label(record, key) {
    const supplied = record[`${key}_label`];
    if (typeof supplied === 'string' && supplied.trim()) return supplied;
    const names = key === 'controller' ? controllerLabels : key === 'information_mode' ? informationLabels : routeLabels;
    return names[record[key]] || String(record[key] || 'Unspecified');
  }

  function value(number, digits = 2, scale = 1) {
    return typeof number === 'number' && Number.isFinite(number) ? (number * scale).toFixed(digits) : '—';
  }

  function appendText(parent, tag, text, className) {
    const element = document.createElement(tag);
    element.textContent = text;
    if (className) element.className = className;
    parent.append(element);
    return element;
  }

  function makeOptions(id, key, allLabel, defaultValue = '') {
    const select = byId(id);
    select.replaceChildren();
    const all = document.createElement('option');
    all.value = '';
    all.textContent = allLabel;
    select.append(all);
    const options = new Map();
    records.forEach((record) => options.set(record[key], label(record, key)));
    for (const [entry, name] of options) {
      const option = document.createElement('option');
      option.value = entry;
      option.textContent = name;
      select.append(option);
    }
    select.value = options.has(defaultValue) ? defaultValue : '';
    select.addEventListener('change', renderResults);
  }

  function renderResults() {
    const route = byId('route-filter').value;
    const controller = byId('controller-filter').value;
    const information = byId('information-filter').value;
    const selected = records.filter((record) => (!route || record.route === route)
      && (!controller || record.controller === controller)
      && (!information || record.information_mode === information));
    const body = byId('results-body');
    body.replaceChildren();
    selected.forEach((record) => {
      const row = document.createElement('tr');
      const controllerCell = appendText(row, 'td', label(record, 'controller'));
      if (!route) appendText(controllerCell, 'span', label(record, 'route'), 'run-detail');
      appendText(row, 'td', label(record, 'information_mode'));
      const runCell = document.createElement('td');
      appendText(runCell, 'span', record.completed ? 'Completed' : 'Stopped', `status-badge ${record.completed ? 'status-completed' : 'status-stopped'}`);
      appendText(runCell, 'span', `${value(record.executed_steps, 0)} / ${value(record.requested_steps, 0)} steps · ${value(record.evaluated_duration_s, 1)} s`, 'run-detail');
      row.append(runCell);
      const metricClass = `numeric${record.completed ? '' : ' partial-value'}`;
      appendText(row, 'td', `${value(record.standoff_rmse_m, 3)}${record.completed ? '' : '*'}`, metricClass);
      appendText(row, 'td', `${value(record.out_of_physical_fov_fraction, 1, 100)}${record.completed ? '' : '*'}`, metricClass);
      appendText(row, 'td', `${value(record.car_box_out_of_physical_fov_fraction, 1, 100)}${record.completed ? '' : '*'}`, metricClass);
      appendText(row, 'td', `${value(record.distance_violation_fraction, 1, 100)}${record.completed ? '' : '*'}`, metricClass);
      appendText(row, 'td', value(record.solve_ms_p95, 1), 'numeric');
      body.append(row);
    });
    if (!selected.length) {
      const row = document.createElement('tr');
      const cell = appendText(row, 'td', 'No recorded run matches these filters.');
      cell.colSpan = 8;
      body.append(row);
    }
    const partialCount = selected.filter((record) => !record.completed).length;
    byId('results-count').textContent = `${selected.length} recorded ${selected.length === 1 ? 'run' : 'runs'} shown${partialCount ? ` · ${partialCount} stopped · * partial-interval metric` : ''}.`;
    byId('separation-notice').hidden = !selected.some((record) => Number.isFinite(record.distance_violation_fraction) && record.distance_violation_fraction > 0);
  }

  function safeUrl(value) {
    if (typeof value !== 'string' || !value.trim()) return null;
    try {
      const parsed = new URL(value, window.location.href);
      if (parsed.origin === window.location.origin && ['http:', 'https:'].includes(parsed.protocol)) return parsed;
      return parsed.protocol === 'https:' ? parsed : null;
    } catch { return null; }
  }

  async function enableResource(id, target, text) {
    const url = safeUrl(target);
    if (!url) return;
    if (url.origin === window.location.origin) {
      try {
        const response = await fetch(url.href, { method: 'HEAD' });
        if (!response.ok) return;
      } catch { return; }
    }
    const old = byId(id);
    const anchor = document.createElement('a');
    anchor.id = id;
    anchor.href = url.href;
    anchor.className = 'button button-secondary';
    const icon = old.querySelector('svg');
    if (icon) anchor.append(icon.cloneNode(true));
    anchor.append(document.createTextNode(text));
    old.replaceWith(anchor);
  }

  function renderTimeline(entries) {
    if (!Array.isArray(entries) || !entries.length) return;
    const timeline = byId('project-timeline');
    timeline.replaceChildren();
    entries.forEach((entry) => {
      if (!entry || typeof entry.title !== 'string' || typeof entry.detail !== 'string') return;
      const item = document.createElement('li');
      const marker = appendText(item, 'span', '', 'timeline-marker');
      marker.setAttribute('aria-hidden', 'true');
      const content = document.createElement('div');
      if (typeof entry.date === 'string') {
        const time = appendText(content, 'time', entry.date);
        if (/^\d{4}-\d{2}-\d{2}$/.test(entry.date)) time.dateTime = entry.date;
      }
      appendText(content, 'h3', entry.title);
      appendText(content, 'p', entry.detail);
      item.append(content);
      timeline.append(item);
    });
  }

  async function loadResults() {
    try {
      const response = await fetch('assets/project-results.json', { cache: 'no-cache' });
      if (!response.ok) throw new Error('Result data not available');
      const data = await response.json();
      if (data.schema_version !== 1 || !Array.isArray(data.results)) throw new Error('Unrecognized result format');
      records = data.results.filter((record) => record && record.plant === 'mujoco_rigid_body'
        && typeof record.controller === 'string' && typeof record.information_mode === 'string'
        && typeof record.completed === 'boolean').map((record) => ({
          ...record, route: String(record.route || record.scenario || 'Unspecified route')
        })).sort((a, b) => a.route.localeCompare(b.route) || (order[a.controller] ?? 99) - (order[b.controller] ?? 99));
      const count = records.length;
      const routes = new Set(records.map((record) => record.route)).size;
      byId('data-status').textContent = count
        ? `${count} recorded rigid-body trials across ${routes} ${routes === 1 ? 'route' : 'routes'}. Select a matched comparison below.`
        : 'No rigid-body trials are included in this release yet.';
      if (count) {
        makeOptions('route-filter', 'route', 'All routes', records.some((record) => record.route === 'team_route') ? 'team_route' : records[0].route);
        makeOptions('controller-filter', 'controller', 'All controllers');
        makeOptions('information-filter', 'information_mode', 'All information modes', 'current_state_cv');
        byId('result-filters').hidden = false;
        byId('results-wrap').hidden = false;
        renderResults();
      }
      if (typeof data.updated_at === 'string') {
        const date = /^\d{4}-\d{2}-\d{2}/.exec(data.updated_at)?.[0] || data.updated_at;
        byId('release-note').textContent = `Results updated ${date}. Completed and stopped runs are retained.`;
      }
      if (typeof data.revision === 'string' && data.revision.trim()) {
        byId('revision-note').textContent = `Recorded source revision ${data.revision.slice(0, 12)}.`;
      }
      renderTimeline(data.timeline);
      await Promise.all([
        enableResource('paper-link', data.paper_url, 'Paper PDF'),
        enableResource('video-link', data.video_url, 'Presentation')
      ]);
    } catch {
      byId('data-status').textContent = 'Recorded results are not available in this preview yet. The method and source links remain available; no numerical result is inferred.';
    }
  }

  function setupPreview() {
    const image = byId('tracking-preview');
    const toggle = byId('animation-toggle');
    const source = byId('reduced-motion-source');
    const motion = window.matchMedia('(prefers-reduced-motion: reduce)');
    let playing = !motion.matches;
    let failedGif = false;
    function updatePreview() {
      // The picture source handles no-JavaScript reduced motion. Once controls
      // are active, an explicit user choice also works for reduced-motion users.
      source.media = 'not all';
      image.src = playing ? 'assets/tracking-preview.gif' : 'assets/tracking-preview.png';
      toggle.textContent = playing ? 'Pause animation' : 'Play animation';
      toggle.setAttribute('aria-pressed', String(playing));
      toggle.hidden = false;
    }
    image.addEventListener('error', () => {
      if (image.src.endsWith('.gif') && !failedGif) {
        failedGif = true;
        playing = false;
        updatePreview();
        toggle.hidden = true;
      } else {
        image.hidden = true;
        toggle.hidden = true;
        byId('preview-unavailable').hidden = false;
      }
    });
    toggle.addEventListener('click', () => { playing = !playing; updatePreview(); });
    motion.addEventListener('change', (event) => { playing = !event.matches; updatePreview(); });
    updatePreview();
    byId('comparison-image').addEventListener('error', () => { byId('comparison-figure').hidden = true; });
    fetch('assets/controller-comparison.pdf', { method: 'HEAD' }).then((response) => {
      if (response.ok) byId('comparison-pdf').hidden = false;
    }).catch(() => {});
  }

  byId('copy-command').addEventListener('click', async () => {
    const button = byId('copy-command');
    try {
      await navigator.clipboard.writeText(byId('reproduce-command').textContent);
      button.textContent = 'Copied';
      byId('copy-status').textContent = 'Reproduction commands copied to the clipboard.';
      window.setTimeout(() => { button.textContent = 'Copy'; }, 2000);
    } catch {
      byId('copy-status').textContent = 'Clipboard access is unavailable. Select and copy the commands directly.';
      button.textContent = 'Select to copy';
    }
  });

  setupPreview();
  loadResults();
})();
