// M16: the dashboard. Talks only to the backend's /api/... endpoints (the same ones benchctl uses).
// No framework and no build step: a few helpers, one function per tab, and an SVG line chart.
"use strict";

// ---- helpers --------------------------------------------------------------------------------
const $ = (sel, root = document) => root.querySelector(sel);
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? "–" : typeof v === "number" ? v.toFixed(d) : esc(v));
const when = (ts) => (ts ? new Date(ts * 1000).toLocaleString() : "–");
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

class ApiError extends Error {
  constructor(status, detail) { super(`${status}: ${detail}`); this.status = status; }
}

async function api(method, path, body) {
  const res = await fetch(path, {
    method, headers: body ? { "Content-Type": "application/json" } : {},
    body: body ? JSON.stringify(body) : undefined,
  });
  const text = await res.text();
  const data = text ? JSON.parse(text) : null;
  if (!res.ok) {
    let d = data && data.detail;
    if (Array.isArray(d)) d = d.map((e) => `${e.loc.slice(1).join(".")}: ${e.msg}`).join("; ");   // 422 from FastAPI
    throw new ApiError(res.status, d ?? res.statusText);
  }
  return data;
}

async function waitFor(id, onTick) {
  for (;;) {
    const r = await api("GET", `/api/runs/${id}`);
    if (r.status !== "running") return r;
    if (onTick) onTick(r);
    await sleep(500);
  }
}

function setMsg(el, text, error = false) { el.textContent = text; el.classList.toggle("error", error); }

// colors live in style.css; read them so the chart follows light/dark mode
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const MODE_SLOT = { "off": "--s1", "gating": "--s2", "gating+recovery": "--s3" };   // color follows the mode, always
const STATUS = {
  NOMINAL: { cls: "good", color: "--good" }, DEGRADED: { cls: "warn", color: "--warn" },
  UNAVAILABLE: { cls: "crit", color: "--crit" }, ALIGNING: { cls: "", color: "--neutral" },
};
const chip = (text, cls = "") => `<span class="chip ${cls}"><span class="dot"></span>${esc(text)}</span>`;

// ---- tabs and polling -----------------------------------------------------------------------
let activeTab = "bench";
function showTab(name) {
  activeTab = name;
  document.querySelectorAll("#tabs button").forEach((b) => b.setAttribute("aria-selected", String(b.dataset.tab === name)));
  document.querySelectorAll(".tab").forEach((s) => { s.hidden = s.id !== `tab-${name}`; });
  if (name === "history") loadHistory();
  if (name === "benchmark") loadBenchmark();
  history.replaceState(null, "", `#${name}`);
}
document.querySelectorAll("#tabs button").forEach((b) => b.addEventListener("click", () => showTab(b.dataset.tab)));

// the bus is polled twice a second, only while a tab that shows it is open
async function pollBus() {
  for (;;) {
    if (activeTab === "live" || activeTab === "bench") {
      try {
        const bus = await api("GET", "/api/bus");
        renderCluster($(activeTab === "live" ? "#live-cluster" : "#bench-cluster"), bus);
        if (activeTab === "live") renderLive(bus);
      } catch (e) { /* the server restarted: try again next tick */ }
    }
    await sleep(500);
  }
}

async function loadHealth() {
  try {
    const h = await api("GET", "/api/health");
    $("#version").textContent = `v${h.version}`;
    $("#health").innerHTML =
      chip(h.target_built ? "C target built" : "C target not built", h.target_built ? "good" : "warn") +
      chip(h.bus_tap ? "bus tap on" : "bus tap off", h.bus_tap ? "good" : "warn");
    if (!h.target_built) $("#bench-form button").title = "build the C target in WSL/Linux first";
  } catch (e) {
    $("#health").innerHTML = chip("backend not reachable", "crit");
  }
}

// ---- the cluster panel (Bench and Live) -----------------------------------------------------
const MAX_AGE = 0.5;   // s: a message older than this is shown dimmed, like a stale value

function renderCluster(el, bus) {
  if (!bus.running) { el.innerHTML = `<p class="muted">Bus tap is off${bus.error ? `: ${esc(bus.error)}` : ""}.</p>`; return; }
  const a = bus.messages.CLUSTER_A, b = bus.messages.CLUSTER_B;
  if (!a || !a.value) { el.innerHTML = `<p class="muted">No CLUSTER frames yet. Is cluster_core running?</p>`; return; }
  const v = a.value, bv = (b && b.value) || {};
  const stale = a.age_s > MAX_AGE ? "stale" : "";
  const lamp = (on, text, kind) => `<span class="lamp ${kind} ${on ? "on" : ""}">${on ? "● " : ""}${esc(text)}</span>`;
  const posCls = { OK: "good", DEGRADED: "warn", UNAVAILABLE: "crit", "NAV DATA LOST": "crit" }[bv.pos_text] || "";
  el.innerHTML = `<div class="cluster ${stale}">
    <div class="gauge"><div class="u">speed</div><div class="v">${v.speed_kph === null ? "--" : v.speed_kph.toFixed(0)}</div><div class="u">km/h</div></div>
    <div class="gauge"><div class="u">engine</div><div class="v">${v.rpm === null ? "--" : v.rpm}</div><div class="u">rpm</div></div>
    <div class="lamps">
      ${lamp(v.left, "◀ left", "info")}${lamp(v.right, "right ▶", "info")}${lamp(v.hazard, "hazard", "red")}
      ${lamp(v.dip, "dipped beam", "info")}${lamp(v.main, "main beam", "info")}
      ${lamp(v.check_engine, "CHECK ENGINE", "amber")}${lamp(v.ecu_fault, "ECU DATA", "amber")}
      ${lamp(v.input_fault, "INPUTS", "amber")}${lamp(v.pos_amber, "POS", "amber")}${lamp(v.pos_red, "POS", "red")}
    </div>
    <div class="pos">${chip(`position: ${bv.pos_text ?? "?"}`, posCls)}
      <span>heading ${bv.heading_deg === null || bv.heading_deg === undefined ? "--" : bv.heading_deg.toFixed(1) + "°"}</span>
      <span class="muted">± ${bv.pos_std_m === null || bv.pos_std_m === undefined ? "--" : bv.pos_std_m.toFixed(2) + " m"}</span>
      ${stale ? chip(`no frame for ${a.age_s.toFixed(1)} s`, "crit") : ""}</div>
  </div>`;
}

// ---- Live -----------------------------------------------------------------------------------
const trail = [];          // [t, x, y] from NAV_POSE, the last 60 s

function renderLive(bus) {
  const m = bus.messages;
  const st = m.NAV_STATE && m.NAV_STATE.value, pose = m.NAV_POSE && m.NAV_POSE.value, diag = m.NAV_DIAG && m.NAV_DIAG.value;
  if (!st) {
    $("#live-nav").innerHTML = `<p class="muted">No NAV_STATE yet. Is nav running (and fed by sensorplay or the bench)?</p>`;
  } else {
    const s = STATUS[st.status] || {};
    $("#live-nav").innerHTML = `<div class="kv ${m.NAV_STATE.age_s > MAX_AGE ? "stale" : ""}">
      <div>status</div><div>${chip(st.status, s.cls)}</div>
      <div>position</div><div>${pose ? `x ${pose.x.toFixed(1)} m, y ${pose.y.toFixed(1)} m` : "–"}</div>
      <div>position σ</div><div>${fmt(st.pos_std_m)} m</div>
      <div>heading</div><div>${fmt(st.heading_deg, 1)}°</div>
      <div>GNSS age</div><div>${fmt(st.gnss_age_s, 1)} s</div>
      <div>speed</div><div>${diag ? fmt(diag.speed) + " m/s" : "–"}</div>
      <div>gyro bias</div><div>${diag ? fmt(diag.bias, 5) + " rad/s" : "–"}</div>
      <div>GNSS rejects</div><div>${diag ? diag.gnss_rejects : "–"}</div>
      <div>recoveries</div><div>${diag ? diag.recoveries : "–"}</div>
      <div>flags</div><div>${st.flag_names.length ? st.flag_names.map((f) => chip(f, "warn")).join(" ") : "–"}</div>
    </div>`;
  }
  const now = performance.now() / 1000;
  if (pose && m.NAV_POSE.age_s < MAX_AGE) {
    const last = trail[trail.length - 1];
    if (!last || last[1] !== pose.x || last[2] !== pose.y) trail.push([now, pose.x, pose.y]);
  }
  while (trail.length && now - trail[0][0] > 60) trail.shift();
  drawTrail($("#live-trail"), trail);

  const rows = Object.entries(m).map(([name, x]) => {
    const bad = Object.entries(x.counts).filter(([k]) => k !== "OK" && k !== "INITIAL");
    const val = x.value ? Object.entries(x.value).slice(0, 4).map(([k, v]) => `${k}=${typeof v === "number" ? +v.toFixed(3) : v}`).join(", ") : "";
    const e2e = x.e2e === "OK" || x.e2e === "INITIAL" ? chip(x.e2e, "good") : chip(x.e2e, "crit");
    return `<tr class="${x.age_s > 1 ? "stale" : ""}"><td>${esc(name)}</td><td class="muted">${esc(x.id)}</td>
      <td class="num">${x.age_s.toFixed(2)} s</td><td>${e2e}</td>
      <td class="small">${esc(val)}</td><td class="small">${bad.map(([k, n]) => `${esc(k)} ${n}`).join(", ")}</td></tr>`;
  });
  $("#live-bus").innerHTML = bus.running
    ? (rows.length ? `<table><tr><th>message</th><th>id</th><th class="num">age</th><th>E2E</th><th>value</th><th>bad frames</th></tr>${rows.join("")}</table>`
      : `<p class="muted">Bus tap is on, but nothing has been heard yet.</p>`)
    : `<p class="muted">Bus tap is off${bus.error ? `: ${esc(bus.error)}` : ""}.</p>`;
}

function drawTrail(el, pts) {
  const W = el.clientWidth || 500, H = 280, P = 30;
  if (pts.length < 2) { el.innerHTML = `<p class="muted">Waiting for NAV_POSE…</p>`; return; }
  const xs = pts.map((p) => p[1]), ys = pts.map((p) => p[2]);
  let x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const span = Math.max(x1 - x0, y1 - y0, 20) / 2, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const k = Math.min(W - 2 * P, H - 2 * P) / (2 * span);                 // same scale on both axes
  const X = (x) => W / 2 + (x - cx) * k, Y = (y) => H / 2 - (y - cy) * k;
  const d = pts.map((p, i) => `${i ? "L" : "M"}${X(p[1]).toFixed(1)},${Y(p[2]).toFixed(1)}`).join("");
  const last = pts[pts.length - 1];
  el.innerHTML = `<svg viewBox="0 0 ${W} ${H}" height="${H}">
    <path class="line" d="${d}" style="stroke:${css("--s1")}"/>
    <circle cx="${X(last[1])}" cy="${Y(last[2])}" r="5" style="fill:${css("--s1")};stroke:${css("--surface")};stroke-width:2"/>
    <text x="${P}" y="${H - 6}">${(2 * span).toFixed(0)} m across, north up</text></svg>`;
}

// ---- the line chart (Scenario lab and History) ----------------------------------------------
// runs: [{label, color, series: {t, err, std, status}}], faults: [{kind, t0, t1}]
function lineChart(el, runs, faults, opts = {}) {
  const W = el.clientWidth || 900, H = opts.height || 300, L = 48, R = 130, T = 12, B = 34;
  const strip = 12, gap = 6, stripsH = runs.length * (strip + gap) + 18;
  const t = runs[0].series.t, tmax = Math.max(...t);
  const band = runs.length === 1;                       // the 2σ band only when there is one run
  // the scale follows the error only: after a lock-out recovery the claimed σ is inflated ×25 for a
  // moment (M6), and that spike would flatten everything else; the band is clipped at the top instead
  let ymax = 0;
  runs.forEach((r) => r.series.err.forEach((e) => { ymax = Math.max(ymax, e); }));
  ymax = niceMax(ymax * 1.05);
  const X = (v) => L + (v / tmax) * (W - L - R), Y = (v) => T + (1 - v / ymax) * (H - T - B);
  const ticks = niceTicks(ymax), tticks = niceTicks(tmax);
  let s = `<svg viewBox="0 0 ${W} ${H + stripsH}" height="${H + stripsH}">`;
  s += `<g class="grid">${ticks.map((v) => `<line x1="${L}" x2="${W - R}" y1="${Y(v)}" y2="${Y(v)}"/>`).join("")}</g>`;
  faults.forEach((f) => {
    s += `<rect class="fault" x="${X(f.t0)}" y="${T}" width="${X(f.t1) - X(f.t0)}" height="${H - T - B}"/>`;
    s += `<text x="${X(f.t0) + 4}" y="${T + 12}">${esc(f.kind)}</text>`;
  });
  if (band) {
    const r = runs[0].series, up = r.t.map((v, i) => `${X(v)},${Y(Math.min(2 * r.std[i], ymax))}`);
    s += `<path d="M${L},${Y(0)} L${up.join(" L")} L${X(tmax)},${Y(0)} Z" style="fill:${runs[0].color};opacity:.16"/>`;
  }
  runs.forEach((r) => {
    const d = r.series.t.map((v, i) => `${i ? "L" : "M"}${X(v).toFixed(1)},${Y(r.series.err[i]).toFixed(1)}`).join("");
    s += `<path class="line" d="${d}" style="stroke:${r.color}"/>`;
  });
  // direct labels at the line ends, pushed apart so they never overlap
  const ends = runs.map((r) => ({ y: Y(r.series.err[r.series.err.length - 1]), r })).sort((a, b) => a.y - b.y);
  for (let i = 1; i < ends.length; i++) ends[i].y = Math.max(ends[i].y, ends[i - 1].y + 14);
  ends.forEach((e) => { s += `<text class="label" x="${W - R + 8}" y="${e.y + 4}">${esc(e.r.label)}</text>`; });
  s += `<line class="axis" x1="${L}" x2="${W - R}" y1="${Y(0)}" y2="${Y(0)}"/>`;
  s += ticks.map((v) => `<text x="${L - 6}" y="${Y(v) + 4}" text-anchor="end">${+v.toFixed(2)}</text>`).join("");
  s += tticks.map((v) => `<text x="${X(v)}" y="${H - B + 16}" text-anchor="middle">${v}</text>`).join("");
  s += `<text x="${W - R}" y="${H - 4}" text-anchor="end">time [s]</text><text x="${L}" y="${T - 2}">position error [m]</text>`;
  // status strips: what the monitor said at every moment, one strip per run
  runs.forEach((r, j) => {
    const y = H + j * (strip + gap);
    const st = r.series.status;
    for (let i = 0; i < st.length; i++) {
      let k = i; while (k + 1 < st.length && st[k + 1] === st[i]) k++;
      const x0 = X(r.series.t[i]), x1 = X(r.series.t[Math.min(k + 1, st.length - 1)]);
      s += `<rect x="${x0}" y="${y}" width="${Math.max(x1 - x0, 1)}" height="${strip}" style="fill:${css((STATUS[st[i]] || {}).color || "--neutral")}"/>`;
      i = k;
    }
    s += `<text x="${W - R + 8}" y="${y + 10}">${esc(r.label)}</text>`;
  });
  s += `<line class="cross" id="cross" y1="${T}" y2="${H + stripsH - 18}" visibility="hidden"/>`;
  s += `<rect id="hit" x="${L}" y="${T}" width="${W - L - R}" height="${H + stripsH - T}" fill="transparent"/></svg>`;
  const legend = (runs.length > 1 ? runs.map((r) => `<span><i style="background:${r.color}"></i>${esc(r.label)}</span>`).join("") :
    `<span><i style="background:${runs[0].color}"></i>error</span><span><i class="box" style="background:${runs[0].color};opacity:.3"></i>2σ the filter claims</span>`) +
    `<span><i class="box" style="background:${css("--fault")}"></i>fault active</span>` +
    Object.entries(STATUS).map(([k, v]) => `<span><i class="box" style="background:${css(v.color)}"></i>${k}</span>`).join("");
  el.innerHTML = `<div class="legend">${legend}</div>${s}`;

  // hover: a crosshair and every run's value at that moment
  const svg = $("svg", el), hit = $("#hit", el), cross = $("#cross", el), tip = $("#tooltip");
  hit.addEventListener("mousemove", (ev) => {
    const box = svg.getBoundingClientRect(), px = (ev.clientX - box.left) * (W / box.width);
    const tv = ((px - L) / (W - L - R)) * tmax;
    let i = 0; while (i + 1 < t.length && Math.abs(t[i + 1] - tv) < Math.abs(t[i] - tv)) i++;
    cross.setAttribute("x1", X(t[i])); cross.setAttribute("x2", X(t[i])); cross.setAttribute("visibility", "visible");
    tip.innerHTML = `<b>t = ${t[i].toFixed(1)} s</b><br>` + runs.map((r) =>
      `<span class="sw" style="background:${r.color}"></span>${esc(r.label)}: ${r.series.err[i].toFixed(2)} m` +
      ` (2σ ${(2 * r.series.std[i]).toFixed(2)} m) ${esc(r.series.status[i])}`).join("<br>");
    tip.hidden = false;
    tip.style.left = `${Math.min(ev.clientX + 14, window.innerWidth - tip.offsetWidth - 8)}px`;
    tip.style.top = `${ev.clientY + 14}px`;
  });
  hit.addEventListener("mouseleave", () => { tip.hidden = true; cross.setAttribute("visibility", "hidden"); });
}

function niceMax(v) {
  if (!(v > 0)) return 1;
  const p = 10 ** Math.floor(Math.log10(v)), m = v / p;
  return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 2.5 ? 2.5 : m <= 5 ? 5 : 10) * p;
}
function niceTicks(max, n = 5) {
  const step = niceMax(max / n), out = [];
  for (let v = 0; v <= max + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}

const METRICS = [["rmse_m", "RMSE, whole drive [m]"], ["max_err_m", "max error [m]"], ["heading_rmse_deg", "heading RMSE [°]"],
  ["within_2sigma", "share of time inside 2σ"], ["gnss_reject_rate", "GNSS rejected"], ["nominal_share", "time NOMINAL"],
  ["recoveries", "recoveries"]];

function metricsTable(runs) {
  const keys = METRICS.concat(Object.keys(runs[0].summary).filter((k) => /^(rmse_during|max_during|detect_delay)_.*(_m|_s)$/.test(k)).map((k) => [k, k]));
  return `<table><tr><th>metric</th>${runs.map((r) => `<th class="num">${esc(r.label)}</th>`).join("")}</tr>` +
    keys.map(([k, name]) => `<tr><td>${esc(name)}</td>${runs.map((r) => `<td class="num">${fmt(r.summary[k], k === "recoveries" ? 0 : 3)}</td>`).join("")}</tr>`).join("") +
    `</table>`;
}

// ---- Bench ----------------------------------------------------------------------------------
async function benchFollow(id, duration) {
  const box = $("#bench-progress"), fill = $(".fill", box), txt = $("#bench-progress-text"), btn = $("#bench-form button");
  box.hidden = false; btn.disabled = true; $("#bench-result").hidden = true;
  const r = await waitFor(id, (run) => {
    const el = Date.now() / 1000 - run.created;
    fill.style.width = `${Math.min(100, (100 * el) / duration)}%`;
    txt.textContent = `run ${id}: ${el.toFixed(0)} of ~${duration.toFixed(0)} s`;
  });
  box.hidden = true; btn.disabled = false;
  setMsg($("#bench-msg"), "");
  showBenchResult($("#bench-result"), r);
}

function showBenchResult(el, r) {
  el.hidden = false;
  if (r.status === "failed") { el.innerHTML = `<h2>Run ${r.id} failed</h2><p class="fail">${esc(r.error)}</p>`; return; }
  const ok = r.passed === r.total;
  el.innerHTML = `<div class="row spread"><h2>Run ${r.id}: ${r.passed} of ${r.total} checks passed</h2>
      ${chip(ok ? "PASS" : "FAIL", ok ? "good" : "crit")}</div>
    <p class="muted small">seed ${r.params.seed}, bounce ${r.params.bounce_ms} ms, took ${(r.finished - r.created).toFixed(1)} s,
      ${r.summary.cluster_frames} cluster frames, ${r.summary.nav_poses} nav poses</p>
    <table><tr><th></th><th>check</th><th>rule</th><th class="num">measured</th><th>limit</th></tr>
    ${r.checks.map((c) => `<tr><td class="${c.passed ? "pass" : "fail"}">${c.passed ? "✓ PASS" : "✗ FAIL"}</td>
      <td>${esc(c.name)}</td><td class="muted">${esc(c.rule)}</td><td class="num">${esc(c.measured)}</td><td class="muted">${esc(c.limit)}</td></tr>`).join("")}
    </table>`;
}

$("#bench-form").addEventListener("submit", async (ev) => {
  ev.preventDefault();
  const f = new FormData(ev.target);
  const body = { seed: +f.get("seed"), bounce_ms: +f.get("bounce_ms"), spawn: f.get("spawn") === "on" };
  try {
    const { id } = await api("POST", "/api/runs/bench", body);
    setMsg($("#bench-msg"), `started run ${id}`);
    await benchFollow(id, 41);
  } catch (e) {
    setMsg($("#bench-msg"), e.message, true);         // 409: a drive is already going; 422: a bad field
    if (e.status === 409) resumeBench();
  }
});

async function resumeBench() {               // after a reload, pick up a drive that is already going
  try {
    const b = await api("GET", "/api/bench");
    if (b.running) await benchFollow(b.id, b.duration_s + 1);
  } catch (e) { /* nothing to resume */ }
}

// ---- Scenario lab ---------------------------------------------------------------------------
let scenarios = [];
async function loadScenarios() {
  const sc = await api("GET", "/api/scenarios");
  scenarios = sc.scenarios;
  const f = $("#lab-form");
  f.scenario.innerHTML = scenarios.map((s) => `<option>${esc(s.name)}</option>`).join("");
  f.scenario.value = "gnss_jump";
  f.mode.innerHTML = sc.modes.map((m) => `<option>${esc(m)}</option>`).join("");
  f.mode.value = "gating+recovery";
  const showFaults = () => {
    const s = scenarios.find((x) => x.name === f.scenario.value);
    $("#lab-faults").textContent = s && s.faults.length
      ? "Faults: " + s.faults.map((q) => `${q.kind} ${q.t0}–${q.t1} s (magnitude ${q.magnitude})`).join(", ") : "No faults: the reference drive.";
  };
  f.scenario.addEventListener("change", showFaults);
  f.all.addEventListener("change", () => { f.mode.disabled = f.all.checked; });
  f.mode.disabled = f.all.checked;
  showFaults();
}

$("#lab-form").addEventListener("submit", async (ev) => {
  ev.preventDefault();
  const f = ev.target, btn = $("button", f), msg = $("#lab-msg");
  const modes = f.all.checked ? [...f.mode.options].map((o) => o.value) : [f.mode.value];
  btn.disabled = true;
  try {
    setMsg(msg, `running ${modes.length} run${modes.length > 1 ? "s" : ""}…`);
    const ids = await Promise.all(modes.map((mode) =>
      api("POST", "/api/runs/scenario", { scenario: f.scenario.value, mode, seed: +f.seed.value }).then((r) => r.id)));
    const done = await Promise.all(ids.map((id) => waitFor(id)));
    const failed = done.find((r) => r.status === "failed");
    if (failed) throw new Error(`run ${failed.id} failed: ${failed.error}`);
    setMsg(msg, `runs ${ids.join(", ")} done (also in History)`);
    showScenarioRuns($("#lab-result"), $("#lab-chart"), $("#lab-metrics"), done.map((r) => ({ ...r, label: r.params.mode, color: css(MODE_SLOT[r.params.mode]) })));
  } catch (e) {
    setMsg(msg, e.message, true);
  } finally { btn.disabled = false; }
});

function showScenarioRuns(box, chartEl, metricsEl, runs) {
  box.hidden = false;
  runs = runs.map((r) => ({ ...r, series: r.summary.series }));      // the chart reads run.series
  lineChart(chartEl, runs, runs[0].summary.series.faults);
  metricsEl.innerHTML = `<h3>Metrics</h3>${metricsTable(runs)}`;
}

// ---- History --------------------------------------------------------------------------------
const picked = new Set();
const what = (r) => r.kind === "scenario" ? `${r.params.scenario} (${r.params.mode}, seed ${r.params.seed})`
  : `standard drive (seed ${r.params.seed}, bounce ${r.params.bounce_ms} ms${r.params.spawn ? "" : ", no spawn"})`;
function result(r) {
  if (r.status === "running") return chip("running", "");
  if (r.status === "failed") return chip(`failed: ${r.error || ""}`, "crit");
  if (r.kind === "bench") return chip(`${r.passed} of ${r.total} checks`, r.passed === r.total ? "good" : "crit");
  return `RMSE ${fmt(r.summary.rmse_m)} m, max ${fmt(r.summary.max_err_m, 1)} m`;
}

async function loadHistory() {
  const kind = $("#hist-kind").value;
  const runs = await api("GET", `/api/runs?limit=100${kind ? `&kind=${kind}` : ""}`);
  [...picked].forEach((id) => { if (!runs.some((r) => r.id === id)) picked.delete(id); });
  $("#hist-table").innerHTML = runs.length ? `<table><tr><th></th><th class="num">id</th><th>started</th><th>kind</th><th>what</th><th>result</th><th></th></tr>
    ${runs.map((r) => `<tr class="clickable" data-id="${r.id}">
      <td>${r.kind === "scenario" && r.status === "done" ? `<input type="checkbox" data-pick="${r.id}" ${picked.has(r.id) ? "checked" : ""}>` : ""}</td>
      <td class="num">${r.id}</td><td>${when(r.created)}</td><td>${esc(r.kind)}</td><td>${esc(what(r))}</td><td>${result(r)}</td>
      <td>${r.status === "running" ? "" : `<button class="link" data-del="${r.id}" title="delete run ${r.id}">delete</button>`}</td></tr>`).join("")}
    </table>` : `<p class="muted">No runs yet. Start one in Bench or Scenario lab.</p>`;
  $("#hist-compare").disabled = picked.size < 2;
}

$("#hist-table").addEventListener("click", async (ev) => {
  const pick = ev.target.dataset.pick, del = ev.target.dataset.del;
  if (pick) {
    const id = +pick;
    if (ev.target.checked) { if (picked.size >= 3) { ev.target.checked = false; return; } picked.add(id); } else picked.delete(id);
    $("#hist-compare").disabled = picked.size < 2;
    return;
  }
  if (del) {
    if (!confirm(`Delete run ${del}? This cannot be undone.`)) return;
    try { await api("DELETE", `/api/runs/${del}`); picked.delete(+del); $("#hist-detail").hidden = true; } catch (e) { alert(e.message); }
    loadHistory();
    return;
  }
  const tr = ev.target.closest("tr[data-id]");
  if (tr) showDetail(+tr.dataset.id);
});

async function showDetail(id) {
  const r = await api("GET", `/api/runs/${id}`), box = $("#hist-detail");
  document.querySelectorAll("#hist-table tr").forEach((tr) => tr.classList.toggle("selected", tr.dataset.id === String(id)));
  box.hidden = false;
  if (r.kind === "bench" || r.status !== "done") { showBenchResult(box, r); return; }
  box.innerHTML = `<h2>Run ${r.id}: ${esc(what(r))}</h2><div class="chart" id="hist-chart"></div><div id="hist-metrics"></div>`;
  showScenarioRuns(box, $("#hist-chart"), $("#hist-metrics"), [{ ...r, label: r.params.mode, color: css(MODE_SLOT[r.params.mode]) }]);
}

$("#hist-compare").addEventListener("click", async () => {
  const runs = await Promise.all([...picked].sort((a, b) => a - b).map((id) => api("GET", `/api/runs/${id}`)));
  const same = runs.every((r) => r.params.scenario === runs[0].params.scenario);
  const box = $("#hist-detail");
  box.hidden = false;
  box.innerHTML = `<h2>Compare runs ${runs.map((r) => r.id).join(", ")}</h2>
    ${same ? "" : `<p class="msg error">These runs are different scenarios: the fault bands shown are those of run ${runs[0].id}.</p>`}
    <div class="chart" id="hist-chart"></div><div id="hist-metrics"></div>`;
  // here the entity is the run, so runs take the slots in id order
  const slots = ["--s1", "--s2", "--s3"];
  showScenarioRuns(box, $("#hist-chart"), $("#hist-metrics"),
    runs.map((r, i) => ({ ...r, label: `#${r.id} ${r.params.mode} s${r.params.seed}`, color: css(slots[i]) })));
});
$("#hist-kind").addEventListener("change", loadHistory);
$("#hist-refresh").addEventListener("click", loadHistory);

// ---- Benchmark ------------------------------------------------------------------------------
let bench = null;
async function loadBenchmark() {
  if (!bench) bench = await api("GET", "/api/benchmark");
  renderBenchmark();
}

function renderBenchmark() {
  const el = $("#bm-table");
  if (!bench.available) { el.innerHTML = `<p class="muted">No benchmark yet: ${esc(bench.hint)}.</p>`; return; }
  $("#bm-seeds").textContent = bench.seeds ? `mean over ${bench.seeds} seeds` : "";
  const metric = $("#bm-metric").value;
  const value = (row) => {
    if (metric === "during") { const k = Object.keys(row).find((x) => /^rmse_during_.*_m$/.test(x)); return k ? row[k] : null; }
    if (metric === "detect") { const k = Object.keys(row).find((x) => /^detect_delay_.*_s$/.test(x)); return k ? row[k] : null; }
    return row[metric];
  };
  const modes = [...new Set(bench.rows.map((r) => r.mode))];
  const names = [...new Set(bench.rows.map((r) => r.scenario))];
  const body = names.map((name) => {
    const vals = modes.map((m) => { const r = bench.rows.find((x) => x.scenario === name && x.mode === m); return r ? value(r) : null; });
    const ok = vals.filter((v) => v !== null);
    if (!ok.length) return `<tr><td>${esc(name)}</td>${modes.map(() => `<td class="num muted">–</td>`).join("")}</tr>`;
    const max = Math.max(...ok), best = Math.min(...ok);
    return `<tr><td>${esc(name)}</td>${vals.map((v, j) => v === null ? `<td class="num muted">–</td>` :
      `<td class="num"><div class="dbar"><span class="${v === best && ok.length > 1 && max > best ? "best" : ""}">${v === best && ok.length > 1 && max > best ? "★ " : ""}${fmt(v)}</span>
       <div class="track"><div class="b" style="width:${max > 0 ? (100 * v) / max : 0}%;background:${css(MODE_SLOT[modes[j]] || "--s1")}"></div></div></div></td>`).join("")}</tr>`;
  });
  el.innerHTML = `<table><tr><th>scenario</th>${modes.map((m) => `<th class="num">${esc(m)}</th>`).join("")}</tr>${body.join("")}</table>`;
}
$("#bm-metric").addEventListener("change", renderBenchmark);

// ---- start ----------------------------------------------------------------------------------
loadHealth();
setInterval(loadHealth, 5000);
loadScenarios().catch((e) => setMsg($("#lab-msg"), e.message, true));
pollBus();
resumeBench();
const TABS = [...document.querySelectorAll("#tabs button")].map((b) => b.dataset.tab);
const wanted = location.hash.slice(1);
showTab(TABS.includes(wanted) ? wanted : "bench");
