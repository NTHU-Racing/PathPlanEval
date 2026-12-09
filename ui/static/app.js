"use strict";
// ============================================================================================ utilities
const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const isNum = (v) => typeof v === "number" && Number.isFinite(v);
const fmt = (v, d = 3) => !isNum(v) ? (v === null || v === undefined ? "–" : String(v)) : v.toFixed(d);
const pct = (v, d = 1) => !isNum(v) ? "–" : (100 * v).toFixed(d) + "%";
const mean = (a) => { const b = a.filter(isNum); return b.length ? b.reduce((x, y) => x + y, 0) / b.length : null; };
const quant = (a, q) => { const b = a.filter(isNum).sort((x, y) => x - y); return b.length ? b[Math.min(b.length - 1, Math.floor(q * b.length))] : null; };
const dur = (s) => !isNum(s) ? "–" : s < 90 ? `${Math.round(s)} s` : s < 5400 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h`;
const splitG = (s) => (s || "").split(";").filter(Boolean);

let REF = null;                       // /api/reference
const gateRef = (id) => (REF && REF.gates.find((g) => g.id === id)) || { id, title: id, checks: "", cause: "" };
const gateName = (id) => gateRef(id).title;
const metricRef = (id) => { if (REF) for (const g of REF.metrics) for (const m of g.items) if (m.id === id) return m; return null; };
const info = (anchor, tip = "") => `<a class="info" href="#ref/${anchor}" data-tip="${esc(tip || "Open the explanation")}">ⓘ</a>`;

let busy = 0;
function status(msg, isBusy) {
  busy = Math.max(0, busy + (isBusy === true ? 1 : isBusy === false ? -1 : 0));
  $("#status").textContent = msg || "";
  $("#status").classList.toggle("busy", busy > 0);
}
async function api(path, body) {
  const r = await fetch(path, body ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {});
  const j = await r.json();
  if (!r.ok || (j && j.error)) throw new Error((j && j.error) || r.statusText);
  return j;
}
function perceptionOf(prefix) {
  const v = (id) => { const e = $(`#${prefix}-${id}`); return e && e.value !== "" ? +e.value : null; };
  const p = { sense_range: v("range"), fov_deg: v("fov"), pos_noise: v("noise"), miss_prob: v("miss"), unknown_color_prob: v("unk") };
  if (p.fov_deg !== null && p.fov_deg >= 360) p.fov_deg = null;
  for (const k of Object.keys(p)) if (p[k] === null || p[k] === 0) delete p[k];
  return p;
}
function fillPlanners() {
  const ok = S.config.planners.filter((p) => !p.error);
  for (const id of ["#j-planner", "#r-planner"]) {
    const cur = $(id).value;
    $(id).innerHTML = ok.map((p) => `<option value="${esc(p.name)}">${esc(p.name)}</option>`).join("");
    $(id).value = ok.some((p) => p.name === cur) ? cur : (ok.find((p) => p.name === "th11") || ok[0] || {}).name || "";
  }
  fillConfigs("#j-planner", "#j-params"); fillConfigs("#r-planner", "#r-params");
  $("#j-planners").innerHTML = S.config.planners.map((p) => `<div class="pl ${p.error ? "err" : ""}"><b>${esc(p.name)}</b><br>
    ${p.error ? `<span style="color:var(--fail)">failed to load: ${esc(p.error)}</span>` : `<span class="muted">${esc(p.description)}</span><br><span class="small">${p.configs.length} config file(s)</span>`}</div>`).join("");
}
function fillConfigs(psel, csel) {
  const p = S.config.planners.find((x) => x.name === $(psel).value);
  const cfgs = p ? p.configs : [];
  $(csel).innerHTML = cfgs.length ? cfgs.map((c) => `<option value="${esc(c)}" ${p.default_config === c ? "selected" : ""}>${esc(c.split("/").pop())}</option>`).join("") : `<option value="">(none)</option>`;
  if (psel === "#j-planner") $("#j-pdesc").textContent = p ? p.description : "";
}
const readFile = (input) => input.files[0] ? input.files[0].text().then((t) => JSON.parse(t)) : Promise.resolve(null);

// tooltips: any element with data-tip
(() => {
  const tip = $("#tip");
  document.addEventListener("mouseover", (e) => {
    const el = e.target.closest("[data-tip]");
    if (!el || !el.dataset.tip) { tip.hidden = true; return; }
    tip.textContent = el.dataset.tip; tip.hidden = false;
  });
  document.addEventListener("mousemove", (e) => {
    if (tip.hidden) return;
    const w = tip.offsetWidth, h = tip.offsetHeight;
    tip.style.left = Math.min(window.innerWidth - w - 8, e.clientX + 12) + "px";
    tip.style.top = (e.clientY + 16 + h > window.innerHeight ? e.clientY - h - 10 : e.clientY + 16) + "px";
  });
})();

// ============================================================================================ map view
class MapView {
  constructor(canvas) {
    this.c = canvas; this.ctx = canvas.getContext("2d");
    this.scale = 5; this.ox = 0; this.oy = 0; this.draw = null; this.bounds = null;
    let drag = null;
    canvas.addEventListener("pointerdown", (e) => { drag = { x: e.clientX, y: e.clientY, ox: this.ox, oy: this.oy }; canvas.setPointerCapture(e.pointerId); canvas.classList.add("drag"); });
    canvas.addEventListener("pointermove", (e) => {
      if (!drag) return;
      this.ox = drag.ox + (e.clientX - drag.x); this.oy = drag.oy + (e.clientY - drag.y);
      this.userMoved = true; this.render();
    });
    const end = () => { drag = null; canvas.classList.remove("drag"); };
    canvas.addEventListener("pointerup", end); canvas.addEventListener("pointercancel", end);
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      const r = canvas.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
      const f = Math.exp(-e.deltaY * 0.0015);
      this.ox = mx - (mx - this.ox) * f; this.oy = my - (my - this.oy) * f; this.scale *= f;
      this.userMoved = true; this.render();
    }, { passive: false });
    new ResizeObserver(() => this.render()).observe(canvas);
  }
  w2s(x, y) { return [this.ox + x * this.scale, this.oy - y * this.scale]; }
  fit(b = this.bounds, pad = 24) {
    if (!b) return;
    this.bounds = b;
    const W = this.c.clientWidth, H = this.c.clientHeight;
    if (!W || !H) return;
    const s = Math.min((W - 2 * pad) / Math.max(b[2] - b[0], 1), (H - 2 * pad) / Math.max(b[3] - b[1], 1));
    this.scale = s; this.ox = W / 2 - s * (b[0] + b[2]) / 2; this.oy = H / 2 + s * (b[1] + b[3]) / 2;
    this.userMoved = false; this.render();
  }
  center(x, y) { const W = this.c.clientWidth, H = this.c.clientHeight; this.ox = W / 2 - x * this.scale; this.oy = H / 2 + y * this.scale; }
  render() {
    const c = this.c, dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) return;
    if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
    const g = this.ctx;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    this.grid(g, W, H);
    if (this.draw) this.draw(g, this);
  }
  grid(g, W, H) {
    let step = 10; while (step * this.scale < 40) step *= 2; while (step * this.scale > 160) step /= 2;
    g.strokeStyle = css("--grid"); g.lineWidth = 1; g.beginPath();
    const x0 = Math.floor(-this.ox / this.scale / step) * step, x1 = (W - this.ox) / this.scale;
    for (let x = x0; x <= x1; x += step) { const sx = Math.round(this.ox + x * this.scale) + .5; g.moveTo(sx, 0); g.lineTo(sx, H); }
    const y0 = Math.floor((this.oy - H) / this.scale / step) * step, y1 = this.oy / this.scale;
    for (let y = y0; y <= y1; y += step) { const sy = Math.round(this.oy - y * this.scale) + .5; g.moveTo(0, sy); g.lineTo(W, sy); }
    g.stroke();
    g.fillStyle = css("--muted"); g.font = "11px system-ui"; g.fillText(`grid ${step} m`, 8, H - 8);
  }
  line(g, pts, color, width = 1.5, dash = null, closed = false) {
    if (!pts || pts.length < 2) return;
    g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash || []); g.beginPath();
    let pen = false;
    for (const p of pts) {
      if (!p || p[0] === null || p[1] === null) { pen = false; continue; }
      const [x, y] = this.w2s(p[0], p[1]);
      if (pen) g.lineTo(x, y); else { g.moveTo(x, y); pen = true; }
    }
    if (closed && pts[0]) { const [x, y] = this.w2s(pts[0][0], pts[0][1]); g.lineTo(x, y); }
    g.stroke(); g.setLineDash([]);
  }
  dots(g, pts, color, r = 3, stroke = null) {
    if (!pts) return;
    g.fillStyle = color;
    for (const p of pts) {
      if (!p || p[0] === null) continue;
      const [x, y] = this.w2s(p[0], p[1]);
      g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.fill();
      if (stroke) { g.strokeStyle = stroke; g.lineWidth = 0.8; g.stroke(); }
    }
  }
  rings(g, pts, color, r = 7) {
    g.strokeStyle = color; g.lineWidth = 1.8;
    for (const p of pts) { if (!p) continue; const [x, y] = this.w2s(p[0], p[1]); g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.stroke(); }
  }
  car(g, pose, color) {
    const [x, y] = this.w2s(pose[0], pose[1]), a = -pose[2], s = Math.max(7, 1.6 * this.scale);
    g.save(); g.translate(x, y); g.rotate(a); g.fillStyle = color; g.strokeStyle = css("--panel"); g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(s, 0); g.lineTo(-s * .6, s * .55); g.lineTo(-s * .3, 0); g.lineTo(-s * .6, -s * .55); g.closePath(); g.fill(); g.stroke(); g.restore();
  }
}
function boundsOf(...lists) {
  let b = [Infinity, Infinity, -Infinity, -Infinity];
  for (const L of lists) for (const p of L || []) { if (!p || p[0] === null) continue; b = [Math.min(b[0], p[0]), Math.min(b[1], p[1]), Math.max(b[2], p[0]), Math.max(b[3], p[1])]; }
  return Number.isFinite(b[0]) ? b : [-10, -10, 10, 10];
}
const CONE_COL = () => ({ 1: css("--blue"), 2: css("--yellow"), 3: css("--orange"), 4: css("--orange-big") });
function drawTrack(g, v, map, layers) {
  if (!map) return;
  if (layers.track) { v.line(g, map.left, css("--track"), 1, null, true); v.line(g, map.right, css("--track"), 1, null, true); }
  if (layers.centerline) v.line(g, map.centerline, css("--centerline"), 1, [4, 4], true);
  if (layers.cones) {
    const col = CONE_COL(), r = Math.max(2.5, Math.min(5, 0.25 * v.scale));
    map.cones.forEach((p, i) => v.dots(g, [p], col[map.colors[i]] || css("--muted"), r, css("--panel")));
  }
}
function drawTrajectory(g, v, geom, failSet, width = 2.6) {
  const xy = geom.xy; if (!xy || xy.length < 2) return;
  const ok = css("--pass"), bad = css("--fail");
  g.lineWidth = width; g.lineCap = "round";
  for (let i = 0; i < xy.length - 1; i++) {
    const [x0, y0] = v.w2s(xy[i][0], xy[i][1]), [x1, y1] = v.w2s(xy[i + 1][0], xy[i + 1][1]);
    g.strokeStyle = failSet.has(i) || failSet.has(i + 1) ? bad : ok;
    g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1, y1); g.stroke();
  }
  g.lineCap = "butt";
}
function gateHighlight(g, v, gate, geom, map) {
  if (!gate || !gate.failing_indices || !gate.failing_indices.length) return;
  const pts = gate.name === "cone_intrusion" ? gate.failing_indices.map((i) => map.cones[i]) : gate.failing_indices.map((i) => geom.xy[i]);
  v.rings(g, pts, css("--fail"), 8);
}
function failSetOf(rep) {
  const s = new Set();
  for (const g of rep.gates) if (!g.passed && g.name !== "cone_intrusion") g.failing_indices.forEach((i) => s.add(i));
  return s;
}

// ============================================================================================ charts
function setupCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1, W = canvas.clientWidth, H = canvas.clientHeight;
  if (!W || !H) return null;
  canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
  const g = canvas.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  return { g, W, H };
}
function lineChart(canvas, { x, series, xlabel = "", hlines = [], cursor = null, markers = null, ymin = null, ymax = null, onClick = null }) {
  const c = setupCanvas(canvas); if (!c) return; const { g, W, H } = c;
  const L = 38, R = 8, T = 8, B = xlabel ? 22 : 12;
  if (!x || !x.length) { g.fillStyle = css("--muted"); g.font = "12px system-ui"; g.fillText("no data", L, H / 2); canvas.onclick = null; return; }
  let lo = Infinity, hi = -Infinity;
  for (const s of series) for (const v of s.y) if (isNum(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  for (const h of hlines) { lo = Math.min(lo, h.y); hi = Math.max(hi, h.y); }
  if (ymin !== null) lo = ymin; if (ymax !== null) hi = ymax;
  if (!Number.isFinite(lo)) { lo = 0; hi = 1; }
  if (hi - lo < 1e-9) { hi += 1; lo -= 1; }
  const x0 = x[0], x1 = x[x.length - 1] === x0 ? x0 + 1 : x[x.length - 1];
  const sx = (v) => L + (v - x0) / (x1 - x0) * (W - L - R), sy = (v) => T + (hi - v) / (hi - lo) * (H - T - B);
  g.strokeStyle = css("--grid"); g.fillStyle = css("--muted"); g.font = "10px system-ui"; g.lineWidth = 1;
  for (let i = 0; i <= 3; i++) {
    const v = lo + (hi - lo) * i / 3, y = Math.round(sy(v)) + .5;
    g.beginPath(); g.moveTo(L, y); g.lineTo(W - R, y); g.stroke();
    g.fillText(Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2), 2, y + 3);
  }
  if (xlabel) { g.fillText(`${fmt(x0, 0)}`, L, H - 6); g.textAlign = "right"; g.fillText(`${fmt(x1, 0)} ${xlabel}`, W - R, H - 6); g.textAlign = "left"; }
  for (const h of hlines) { g.strokeStyle = h.color; g.setLineDash([4, 3]); g.beginPath(); g.moveTo(L, sy(h.y)); g.lineTo(W - R, sy(h.y)); g.stroke(); g.setLineDash([]); if (h.label) { g.fillStyle = h.color; g.textAlign = "right"; g.fillText(h.label, W - R - 2, sy(h.y) - 3); g.textAlign = "left"; } }
  if (markers) for (const m of markers) { g.fillStyle = m.color; g.fillRect(sx(m.x) - 0.5, H - B - 6, Math.max(1, (W - L - R) / x.length), 6); }
  for (const s of series) {
    g.strokeStyle = s.color; g.lineWidth = s.width || 1.4; g.setLineDash(s.dash || []); g.beginPath();
    let pen = false;
    x.forEach((xv, i) => { const v = s.y[i]; if (!isNum(v)) { pen = false; return; } const px = sx(xv), py = sy(v); pen ? g.lineTo(px, py) : g.moveTo(px, py); pen = true; });
    g.stroke(); g.setLineDash([]);
  }
  if (cursor !== null) { g.strokeStyle = css("--car"); g.lineWidth = 1.5; g.beginPath(); g.moveTo(sx(cursor), T); g.lineTo(sx(cursor), H - B); g.stroke(); }
  let lx = L + 6; g.font = "10px system-ui";
  for (const s of series) if (s.label) { g.fillStyle = css("--panel"); const tw = g.measureText(s.label).width; g.fillRect(lx - 2, T, tw + 18, 11); g.fillStyle = s.color; g.fillRect(lx, T + 3, 10, 3); g.fillStyle = css("--muted"); g.fillText(s.label, lx + 13, T + 8); lx += tw + 24; }
  canvas.onclick = onClick ? (e) => { const r = canvas.getBoundingClientRect(); onClick(x0 + (e.clientX - r.left - L) / (W - L - R) * (x1 - x0)); } : null;
}
function histogram(canvas, values, { min, max, bins = 20, cmp = null, fmtX = (v) => fmt(v, 2), marker = null }) {
  const c = setupCanvas(canvas); if (!c) return; const { g, W, H } = c;
  const L = 30, R = 6, T = 6, B = 18;
  const vals = values.filter(isNum);
  if (!vals.length) { g.fillStyle = css("--muted"); g.font = "12px system-ui"; g.fillText("no data", L, H / 2); return; }
  if (min === undefined) min = Math.min(...vals); if (max === undefined) max = Math.max(...vals);
  if (max - min < 1e-9) max = min + 1;
  const count = (vs) => { const h = new Array(bins).fill(0); for (const v of vs) if (isNum(v)) h[Math.max(0, Math.min(bins - 1, Math.floor((v - min) / (max - min) * bins)))]++; return h.map((n) => n / Math.max(1, vs.filter(isNum).length)); };
  const h = count(vals), hc = cmp ? count(cmp) : null;
  const top = Math.max(...h, ...(hc || [0])) || 1;
  const bw = (W - L - R) / bins, sy = (v) => T + (1 - v / top) * (H - T - B);
  g.font = "10px system-ui"; g.fillStyle = css("--muted");
  g.fillText(pct(top, 0), 2, T + 8);
  g.fillStyle = css("--accent");
  h.forEach((v, i) => g.fillRect(L + i * bw + 1, sy(v), bw - 2, H - B - sy(v)));
  if (hc) { g.strokeStyle = css("--fg"); g.lineWidth = 1.2; g.beginPath(); hc.forEach((v, i) => { const y = sy(v); i ? g.lineTo(L + i * bw, y) : g.moveTo(L, y); g.lineTo(L + (i + 1) * bw, y); }); g.stroke(); }
  if (marker !== null) { const x = L + (marker - min) / (max - min) * (W - L - R); g.strokeStyle = css("--fail"); g.setLineDash([3, 3]); g.beginPath(); g.moveTo(x, T); g.lineTo(x, H - B); g.stroke(); g.setLineDash([]); }
  g.fillStyle = css("--muted"); g.fillText(fmtX(min), L, H - 4); g.textAlign = "right"; g.fillText(fmtX(max), W - R, H - 4); g.textAlign = "center"; g.fillText(fmtX((min + max) / 2), L + (W - L - R) / 2, H - 4); g.textAlign = "left";
}

// ============================================================================================ report panel
const METRIC_GROUPS = () => REF ? REF.metrics.map((g) => ({ group: g.group, ids: g.items.map((m) => m.id) })) : [];
function renderReport(el, rep, { title = "", kind = "frame", extra = "", selGate = null, onGate = null } = {}) {
  if (!rep) { el.innerHTML = `<div class="empty muted">No report.</div>`; return; }
  const m = rep.metrics || {};
  const failed = rep.gates.filter((g) => !g.passed);
  let h = `<div class="panel">`;
  if (title) h += `<div class="muted small">${esc(title)}</div>`;
  h += `<div class="verdict"><span class="pill ${rep.passed ? "pass" : "fail"}">${rep.passed ? "PASS" : "FAIL"}</span><span class="big">${fmt(rep.score, 1)}</span><span class="muted small">/ 100</span></div>`;
  h += `<div class="explain">${rep.passed
    ? `All hard gates pass, so the score is 100 minus the penalties below (profile <a href="#ref/profiles">${esc(rep.profile)}</a>).`
    : `Fails ${failed.map((g) => `<b>${esc(gateName(g.name))}</b>`).join(", ")}. Any failed <a href="#ref/gates">hard gate</a> sets the score to 0; without gates it would score <b>${fmt(m.score_if_passed, 1)}</b>.`}</div>${extra}</div>`;

  h += `<div class="panel"><h3>Hard gates ${info("gates", "Pass/fail checks; all must pass")}</h3>`;
  for (const g of rep.gates) {
    const r = gateRef(g.name);
    const cls = !g.applicable ? "na" : g.passed ? "pass" : "fail", ic = !g.applicable ? "–" : g.passed ? "✓" : "✗";
    const val = isNum(g.worst_value) && (isNum(g.limit) || !g.passed) ? `${fmt(g.worst_value, 3)}${isNum(g.limit) ? ` / ${fmt(g.limit, 3)}` : ""}` : "";
    let det = "";
    if (!g.applicable) det = `<span class="det">not applicable: ${esc(g.detail)}</span>`;
    else if (!g.passed) det = `<span class="det"><b>${g.failing_indices.length}</b> ${esc(r.marks || "points")} · ${esc((g.detail || "").replace(/;?\s*\d+ violation\(s\)/, ""))}${r.cause ? `<br>Typical cause: ${esc(r.cause)}` : ""}</span>`;
    h += `<div class="gate ${selGate === g.name ? "sel" : ""}" data-gate="${g.name}" data-tip="${esc(r.checks)} Limit: ${esc(r.limit || "")}. Click to circle failing points.">
      <span class="ic ${cls}">${ic}</span><span>${esc(r.title)} ${info("gate-" + g.name, r.rule)}</span><span class="val">${val}</span>${det}</div>`;
  }
  h += `</div>`;

  const bd = rep.score_breakdown || {};
  const bmax = Math.max(1, ...Object.values(bd).map((v) => v || 0));
  h += `<div class="panel"><h3>Score penalties ${info("score", "Score = 100 − sum of these")}</h3><div class="muted small" style="margin-bottom:6px">Score = 100 − ${fmt(Object.values(bd).reduce((a, b) => a + (b || 0), 0), 2)} = ${fmt(m.score_if_passed, 1)}${rep.passed ? "" : " (gates ignored)"}</div>`;
  for (const [k, v] of Object.entries(bd)) h += `<div class="bd" data-tip="${esc((REF && REF.score_terms.find((t) => t.id === k) || {}).formula || "")}"><span>${esc(k)}</span><span class="track"><span class="fill" style="width:${100 * (v || 0) / bmax}%"></span></span><span class="num">${fmt(v, 2)}</span></div>`;
  h += `</div>`;

  h += `<div class="panel"><h3>Metrics ${info("metrics", "Soft metrics")}</h3><div class="kv">`;
  for (const grp of METRIC_GROUPS()) {
    const ids = grp.ids.filter((k) => k in m);
    if (!ids.length) continue;
    h += `<span class="grp">${esc(grp.group)}</span>`;
    for (const k of ids) { const r = metricRef(k); h += `<span class="k" data-tip="${esc(r ? r.text + (r.better !== "–" ? ` (${r.better} is better)` : "") : "")}">${esc(k)}${r && r.unit !== "–" ? ` <span class="muted">[${esc(r.unit)}]</span>` : ""}</span><span class="v">${fmt(m[k], 3)}</span>`; }
  }
  h += `</div></div>`;
  el.innerHTML = h;
  if (onGate) $$(".gate", el).forEach((d) => d.addEventListener("click", (e) => { if (!e.target.closest("a")) onGate(d.dataset.gate); }));
}

// ============================================================================================ map picker
function mapPicker({ sourceSel, search, list, onPick }) {
  let maps = [], selected = null;
  async function loadSource() {
    status("loading maps…", true);
    try { maps = await api(`/api/maps?source=${encodeURIComponent(sourceSel.value)}`); } finally { status("", false); }
    draw();
  }
  function draw() {
    const q = search.value.trim().toLowerCase();
    const rows = (q ? maps.filter((m) => m.map.toLowerCase().includes(q)) : maps).slice(0, 400);
    list.innerHTML = rows.map((m) => `<div data-map="${esc(m.map)}" class="${m.map === selected ? "sel" : ""} ${m.legal === false ? "illegal" : ""}" ${m.legal === false ? `data-tip="Illegal map: ${esc(m.violations)}"` : ""}>${esc(m.map)}</div>`).join("")
      + (maps.length > rows.length && !q ? `<div class="muted">… ${maps.length - rows.length} more, type to filter</div>` : "");
  }
  list.addEventListener("click", (e) => { const d = e.target.closest("[data-map]"); if (!d) return; selected = d.dataset.map; draw(); onPick(sourceSel.value, selected); });
  search.addEventListener("input", draw);
  sourceSel.addEventListener("change", loadSource);
  return {
    loadSource,
    async select(source, name) {
      if (sourceSel.value !== source) { sourceSel.value = source; await loadSource(); }
      selected = name; search.value = name; draw();
      await onPick(source, name);
    },
  };
}

// ============================================================================================ routing
const S = { config: null, run: null, cmp: null, sortKey: null, sortAsc: true, shown: 100 };
const PAGES = ["run", "results", "inspect", "eval", "ref"];
function route() {
  const [page, anchor] = location.hash.slice(1).split("/");
  const p = PAGES.includes(page) ? page : "results";
  $$(".page").forEach((el) => el.classList.toggle("active", el.id === `page-${p}`));
  $$(".nav a").forEach((a) => a.classList.toggle("active", a.dataset.page === p));
  if (p === "ref") renderReference(anchor);
  if (p === "run") refreshRuns();
  requestAnimationFrame(() => {
    if (p === "inspect") { RUN.view.render(); drawRunCharts(); if (RUN.map && !RUN.view.bounds) fitRun(); }
    if (p === "eval") { EV.view.render(); if (EV.rep) renderEval(); }
    if (p === "results" && S.run) renderBatch();
  });
}
const go = (hash) => { if (location.hash !== hash) location.hash = hash; else route(); };

async function init() {
  [S.config, REF] = await Promise.all([api("/api/config"), api("/api/reference")]);
  const srcOpts = S.config.sources.map((s) => `<option value="${esc(s.id)}">${esc(s.id)} — ${s.count} maps${s.kind === "raw" ? " (raw, unfiltered)" : ""}</option>`).join("");
  for (const id of ["#r-source", "#e-source", "#j-source"]) $(id).innerHTML = srcOpts;
  fillPlanners();
  for (const [ps, cs] of [["#j-planner", "#j-params"], ["#r-planner", "#r-params"]]) $(ps).addEventListener("change", () => fillConfigs(ps, cs));
  $("#e-profile").innerHTML = S.config.profiles.map((p) => `<option>${esc(p)}</option>`).join("");
  initRunPage(); initBatch(); initInspect(); initEval();
  window.addEventListener("hashchange", route);
  route();
  pollJobs();
}

// ============================================================================================ 1. run page
function pipelineHTML() {
  const sim = REF.sim || {};
  const box = (t, s, cls = "") => `<div class="box ${cls}"><b>${t}</b><span>${s}</span></div>`;
  return [
    box("Map", "cones + true track from a dataset; start at the orange cones"),
    box("Planner", `any planner in <code>planners/</code> (TH11, baseline, yours); sees the cones within its sense range`),
    box("Path", `planner nodes → spline from the car, resampled every ${sim.ds ?? 0.5} m with yaw, curvature, corridor widths`),
    box("Frame score", `<a href="#ref/gates">9 hard gates</a> + metrics with <a href="#ref/profiles">${esc(sim.frame_profile || "autocross_lap1")}</a>`, "score"),
    box("Drive", `ideal car moves ${sim.step ?? 1} m along the path, then plans again; stops if it leaves the track`),
    box("Lap score", `driven lap, smoothed, scored with <a href="#ref/profiles">${esc(sim.lap_profile || "trackdrive_lap2")}</a> vs the centerline time`, "score"),
  ].join(`<span class="arrow">→</span>`);
}
function initRunPage() {
  $("#pipeline").innerHTML = pipelineHTML();
  $("#j-workers").value = Math.max(1, (S.config.cpus || 4) - 2);
  const stamp = new Date().toISOString().slice(0, 16).replace(/[-:T]/g, "").replace(/^(\d{8})/, "$1_");
  const autoName = () => `${$("#j-planner").value || "eval"}_${stamp}`;
  $("#j-name").value = autoName();
  $("#j-name").addEventListener("input", () => ($("#j-name").dataset.edited = "1"));
  $("#j-planner").addEventListener("change", () => { if (!$("#j-name").dataset.edited) $("#j-name").value = autoName(); });
  const upd = () => {
    const all = $("#j-scope").value === "all";
    $("#j-limit").disabled = all; $("#j-seed").disabled = all;
    const src = S.config.sources.find((s) => s.id === $("#j-source").value);
    const n = all ? (src ? src.count : 0) : Math.min(+$("#j-limit").value || 0, src ? src.count : Infinity);
    const w = Math.max(1, +$("#j-workers").value || 1);
    const secs = n * 22 / w + (+$("#j-plots").value || 0) * 6;
    $("#j-estimate").innerHTML = `<b>${n.toLocaleString()}</b> maps on ${w} workers ≈ <b>${dur(secs)}</b> <span class="muted">(measured ≈ 22 s per map per worker under full load)</span>`;
  };
  for (const id of ["#j-scope", "#j-limit", "#j-workers", "#j-source", "#j-plots"]) $(id).addEventListener("input", upd);
  upd();
  $("#j-rescan").addEventListener("click", async () => {
    status("reloading planners…", true);
    try { const cfg = await api("/api/config?rescan=1"); S.config.planners = cfg.planners; fillPlanners(); status("planners reloaded", false); }
    catch (e) { status("", false); status(e.message); }
  });
  $("#j-form").addEventListener("submit", async (e) => {
    e.preventDefault(); $("#j-error").textContent = "";
    const body = { name: $("#j-name").value.trim(), source: $("#j-source").value, planner: $("#j-planner").value, config: $("#j-params").value,
      step: +$("#j-step").value, workers: +$("#j-workers").value, plots: +$("#j-plots").value, perception: perceptionOf("j") };
    if ($("#j-scope").value === "sample") { body.limit = +$("#j-limit").value; body.seed = +$("#j-seed").value; }
    try { await api("/api/jobs", body); $("#j-name").value = body.name.replace(/(_\d+)?$/, (m) => "_" + ((parseInt(m.slice(1)) || 1) + 1)); pollJobs(); }
    catch (err) { $("#j-error").textContent = err.message; }
  });
}
let jobTimer = null;
async function pollJobs() {
  clearTimeout(jobTimer);
  let jobs = [];
  try { jobs = await api("/api/jobs"); } catch (e) { /* server restarting */ }
  const active = jobs.some((j) => j.state === "running" || j.state === "plotting");
  $("#j-jobs").innerHTML = jobs.length ? jobs.map((j) => {
    const frac = j.total ? j.done / j.total : 0;
    const pill = { running: "run", plotting: "run", done: "pass", failed: "fail", cancelled: "warn" }[j.state];
    return `<div class="job"><div class="head"><b>${esc(j.id)}</b><span class="pill ${pill}">${j.state}</span>
      <span class="right">${j.state === "running" || j.state === "plotting" ? `<button class="ghost small" data-cancel="${esc(j.id)}">Cancel</button>` : ""}
      ${j.state === "done" ? `<button class="small" data-open="${esc(j.id)}">Open results →</button>` : ""}</span></div>
      <div class="pbar ${j.state === "done" ? "done" : j.state === "failed" ? "bad" : ""}"><div style="width:${100 * (j.state === "done" ? 1 : frac)}%"></div></div>
      <div class="muted small">${j.done}/${j.total || "?"} maps · <b>${esc(j.planner)}</b> ${esc(j.params)} · ${esc(j.source)} · ${dur(j.elapsed)} elapsed${j.eta ? ` · ~${dur(j.eta)} left` : ""}${j.state === "plotting" ? " · drawing plots" : ""}</div>
      ${j.log_tail ? `<pre>${esc(j.log_tail)}</pre>` : ""}</div>`;
  }).join("") : `<div class="muted">No jobs started from this page yet.</div>`;
  $$("[data-cancel]").forEach((b) => b.onclick = async () => { if (confirm(`Cancel run ${b.dataset.cancel}? Results so far are discarded.`)) { await api("/api/jobs/cancel", { id: b.dataset.cancel }); pollJobs(); } });
  $$("[data-open]").forEach((b) => b.onclick = () => openRun(b.dataset.open));
  $("#nav-jobs").innerHTML = jobs.filter((j) => j.state === "running" || j.state === "plotting").map((j) =>
    `<a href="#run" class="muted">${esc(j.id)}<div class="pbar"><div style="width:${100 * (j.total ? j.done / j.total : 0)}%"></div></div></a>`).join("");
  if (S._wasActive && !active) await refreshRuns();
  S._wasActive = active;
  jobTimer = setTimeout(pollJobs, active ? 2000 : 10000);
}
async function refreshRuns() {
  const cfg = await api("/api/config"); S.config.runs = cfg.runs;
  $("#j-runs tbody").innerHTML = cfg.runs.map((r) => `<tr data-run="${esc(r.id)}"><td class="mono">${esc(r.id)}</td><td><b>${esc(r.planner)}</b></td><td class="num">${(r.maps || 0).toLocaleString()}</td><td>${esc(r.params)}</td>
    <td class="num">${pct(r.lap_completion)}</td><td class="num">${pct(r.lap_pass)}</td><td class="num">${pct(r.frame_pass)}</td><td class="num">${dur(r.wall)}</td><td><button class="small">Open →</button></td></tr>`).join("")
    || `<tr><td colspan="9" class="muted">No finished runs yet.</td></tr>`;
  $$("#j-runs tbody tr[data-run]").forEach((tr) => tr.onclick = () => openRun(tr.dataset.run));
  fillRunSelects();
}
function fillRunSelects() {
  const cur = $("#b-run").value, cmp = $("#b-cmp").value;
  const opts = S.config.runs.map((r) => `<option value="${esc(r.id)}">${esc(r.id)} — ${esc(r.planner)}, ${(r.maps || 0).toLocaleString()} maps, ${esc(r.params)}</option>`).join("");
  $("#b-run").innerHTML = opts; $("#b-cmp").innerHTML = `<option value="">— none —</option>` + opts;
  if (cur && S.config.runs.some((r) => r.id === cur)) $("#b-run").value = cur;
  $("#b-cmp").value = cmp;
}
async function openRun(id) { await refreshRuns(); $("#b-run").value = id; go("#results"); await loadRun(); }

// ============================================================================================ 2. results
function initBatch() {
  fillRunSelects();
  $("#b-run").addEventListener("change", loadRun);
  $("#b-cmp").addEventListener("change", loadCmp);
  for (const id of ["#b-search", "#b-outcome", "#b-lap", "#b-legal", "#b-gate"]) $(id).addEventListener("input", () => { S.shown = 100; renderBatch(); });
  $("#b-reset").addEventListener("click", () => { $("#b-search").value = ""; $("#b-outcome").value = ""; $("#b-lap").value = ""; $("#b-legal").value = "legal"; $("#b-gate").value = ""; renderBatch(); });
  $("#b-more").addEventListener("click", () => { S.shown += 200; renderTable(); });
  $("#modal-close").addEventListener("click", () => ($("#modal").hidden = true));
  $("#modal").addEventListener("click", (e) => { if (e.target.id === "modal") $("#modal").hidden = true; });
  if (S.config.runs.length) loadRun();
  else $("#b-questions").innerHTML = `<div class="panel muted">No finished runs yet. Start one in <a href="#run">Run evaluation</a>.</div>`;
}
async function fetchRun(id) {
  status("loading run…", true);
  try { const r = await api(`/api/run?id=${encodeURIComponent(id)}`); r.rows.forEach((x) => (x.lap_ratio = x.lap_t_ref ? x.lap_t_lap / x.lap_t_ref : null)); return r; }
  finally { status("", false); }
}
async function loadRun() {
  try { S.run = await fetchRun($("#b-run").value); } catch (e) { status(e.message); return; }
  const outcomes = [...new Set(S.run.rows.map((r) => r.outcome))].sort();
  $("#b-outcome").innerHTML = `<option value="">any</option>` + outcomes.map((o) => `<option>${esc(o)}</option>`).join("");
  const lg = [...new Set(S.run.rows.flatMap((r) => splitG(r.lap_failed_gates)))].sort();
  $("#b-gate").innerHTML = `<option value="">any</option><optgroup label="Frames failing (any frame)">` + S.run.gates.map((g) => `<option value="f:${g}">${esc(gateName(g))}</option>`).join("") +
    `</optgroup><optgroup label="Lap failing">` + lg.map((g) => `<option value="l:${g}">${esc(gateName(g))}</option>`).join("") + `</optgroup>`;
  const hasLegal = S.run.rows.some((r) => r.legal !== null && r.legal !== undefined);
  $("#b-legal").disabled = !hasLegal; if (!hasLegal) $("#b-legal").value = "";
  const sm = S.run.summary, rn = sm.run || {};
  $("#b-meta").innerHTML = [`planner <b>${esc(sm.planner || rn.planner || "th11")}</b>`, `config <b>${esc((sm.planner_params || "").split("/").pop())}</b>`,
    rn.perception && (rn.perception.pos_noise || rn.perception.miss_prob || rn.perception.unknown_color_prob || (rn.perception.fov_deg && rn.perception.fov_deg < 360) || rn.perception.sense_range)
      ? `perception: ${esc(Object.entries(rn.perception).filter(([k, v]) => v !== null && k !== "step" && !(k === "fov_deg" && v >= 360) && v !== 0).map(([k, v]) => `${k} ${v}`).join(", "))}` : "perfect perception", rn.maps_source ? esc(rn.maps_source) : "",
    `${(sm.maps || 0).toLocaleString()} maps`, `${sm.step_m} m/step`, `wall ${dur(sm.wall_time_s)}`, rn.finished ? `finished ${esc(rn.finished)}` : ""].filter(Boolean).join(" · ");
  if ($("#b-cmp").value === $("#b-run").value) $("#b-cmp").value = "";
  if ($("#b-cmp").value) await loadCmp(); else { S.cmp = null; renderBatch(); }
}
async function loadCmp() {
  const id = $("#b-cmp").value;
  S.cmp = null;
  if (id) { try { S.cmp = await fetchRun(id); S.cmp.byMap = new Map(S.cmp.rows.map((r) => [r.map, r])); } catch (e) { status(e.message); } }
  renderBatch();
}
function filterRows(rows) {
  const q = $("#b-search").value.trim().toLowerCase(), oc = $("#b-outcome").value, lap = $("#b-lap").value, leg = $("#b-legal").value, gate = $("#b-gate").value;
  return rows.filter((r) => {
    if (q && !r.map.toLowerCase().includes(q)) return false;
    if (oc && r.outcome !== oc) return false;
    if (lap === "pass" && r.lap_passed !== true) return false;
    if (lap === "fail" && r.lap_passed !== false) return false;
    if (lap === "none" && typeof r.lap_passed === "boolean") return false;
    if (leg === "legal" && r.legal !== true) return false;
    if (leg === "illegal" && r.legal !== false) return false;
    if (gate.startsWith("f:") && !((r.fails || {})[gate.slice(2)] > 0)) return false;
    if (gate.startsWith("l:") && !splitG(r.lap_failed_gates).includes(gate.slice(2))) return false;
    return true;
  });
}
function stats(rows) {
  const n = rows.length, frames = rows.reduce((a, r) => a + (r.frames || 0), 0);
  const laps = rows.filter((r) => typeof r.lap_passed === "boolean");
  const gateFrames = {}; for (const r of rows) for (const [g, c] of Object.entries(r.fails || {})) gateFrames[g] = (gateFrames[g] || 0) + c;
  const lapGates = {}; for (const r of laps) for (const g of splitG(r.lap_failed_gates)) lapGates[g] = (lapGates[g] || 0) + 1;
  const outcomes = {}; for (const r of rows) outcomes[r.outcome] = (outcomes[r.outcome] || 0) + 1;
  return {
    n, frames, laps: laps.length, outcomes, gateFrames, lapGates,
    completion: n ? (outcomes.lap_complete || 0) / n : null,
    lapPass: laps.length ? laps.filter((r) => r.lap_passed).length / laps.length : null,
    lapScore: mean(laps.map((r) => r.lap_score)), lapScoreRaw: mean(laps.map((r) => r.lap_score_if_passed)),
    ratio: mean(laps.map((r) => r.lap_ratio)),
    framePass: frames ? rows.reduce((a, r) => a + (r.frame_pass_rate || 0) * (r.frames || 0), 0) / frames : null,
    frameScore: mean(rows.map((r) => r.frame_score_mean)),
    sources: (() => { const c = {}; for (const r of rows) for (const kv of (r.sources || "").split(";")) { const i = kv.lastIndexOf(":"); if (i > 0) c[kv.slice(0, i)] = (c[kv.slice(0, i)] || 0) + (+kv.slice(i + 1)); } return c; })(),
    msP99: quant(rows.map((r) => r.plan_ms_max), 0.99), msMean: mean(rows.map((r) => r.plan_ms_mean)),
  };
}
function renderBatch() {
  if (!S.run) return;
  const rows = filterRows(S.run.rows), st = stats(rows);
  let cs = null, crows = null, sh = null;     // sh: this run on the maps both runs share (deltas use it)
  if (S.cmp) { const shared = rows.filter((r) => S.cmp.byMap.has(r.map)); sh = stats(shared); crows = shared.map((r) => S.cmp.byMap.get(r.map)); cs = stats(crows); }
  // ---- three questions
  const kpi = (label, val, tip, { cur, prev, better = "higher", unit = "pp", sub = "" } = {}) => {
    let d = "";
    if (cs && isNum(cur) && isNum(prev) && cs.n) {
      const diff = unit === "pp" ? 100 * (cur - prev) : cur - prev;
      const good = better === "higher" ? diff > 1e-9 : diff < -1e-9, same = Math.abs(diff) < ({ pp: 0.05, pts: 0.05, ms: 0.5 }[unit] ?? 0.0005);
      d = `<div class="d ${same ? "same" : good ? "good" : "bad"}" data-tip="Difference on the ${cs.n} maps both runs evaluated">${same ? "no change" : `${diff >= 0 ? "+" : ""}${diff.toFixed(unit === "ms" ? 0 : unit === "" ? 3 : 1)} ${unit}`} vs ${esc(S.cmp.id)}</div>`;
    }
    return `<div class="kpi" data-tip="${esc(tip)}"><div class="k">${label}</div><div class="v">${val}</div>${d}${sub ? `<div class="s">${sub}</div>` : ""}</div>`;
  };
  const q = (title, sub, body) => `<div class="q"><h3>${title}</h3><div class="sub">${sub}</div><div class="kpis">${body}</div></div>`;
  const fails = st.n - (st.outcomes.lap_complete || 0);
  $("#b-questions").innerHTML =
    q("Can it drive the track?", `Closed loop: does the car finish a lap following the planner? ${info("sim", "How the simulation works")}`,
      kpi("Lap completed", pct(st.completion), "Share of maps where the car drove a full lap on the planner's paths.", { cur: (sh || st).completion, prev: cs && cs.completion }) +
      kpi("Did not finish", fails.toLocaleString(), "Maps ending off track, without a path or timing out.", { sub: Object.entries(st.outcomes).filter(([k]) => k !== "lap_complete").map(([k, v]) => `${k} ${v}`).join(" · ") || "none" })) +
    q("Is the driven lap good?", `The whole lap, smoothed, scored as a racing line (<a href="#ref/profiles">trackdrive_lap2</a>).`,
      kpi("Lap passes all gates", pct(st.lapPass), "Share of completed laps that pass every hard gate.", { cur: (sh || st).lapPass, prev: cs && cs.lapPass, sub: `${st.laps.toLocaleString()} laps scored` }) +
      kpi("Mean lap score", fmt(st.lapScore, 1), "0–100; 0 when a gate fails. 'Ignoring gates' shows the penalty-only score.", { cur: (sh || st).lapScore, prev: cs && cs.lapScore, unit: "pts", sub: `ignoring gates ${fmt(st.lapScoreRaw, 1)}` }) +
      kpi("T_lap / T_ref", fmt(st.ratio, 3), "Profiled lap time of the driven line vs the track centerline. Below 1 = faster than the centerline.", { cur: (sh || st).ratio, prev: cs && cs.ratio, better: "lower", unit: "" })) +
    q("Is every planning cycle valid?", `Each 10 Hz output on its own, safety-first (<a href="#ref/profiles">autocross_lap1</a>).`,
      kpi("Frames passing", pct(st.framePass), "Share of planning cycles whose path passes every hard gate.", { cur: (sh || st).framePass, prev: cs && cs.framePass, sub: `${st.frames.toLocaleString()} frames` }) +
      kpi("Mean frame score", fmt(st.frameScore, 1), "Average per-map mean of frame scores (0 for failing frames).", { cur: (sh || st).frameScore, prev: cs && cs.frameScore, unit: "pts" }) +
      kpi("Plan time p99", isNum(st.msP99) ? `${fmt(st.msP99, 0)} ms` : "–", "99th percentile of each map's slowest planning call (measured under full parallel load). Budget at 10 Hz: 100 ms.", { cur: (sh || st).msP99, prev: cs && cs.msP99, better: "lower", unit: "ms", sub: `mean ${fmt(st.msMean, 1)} ms` }));

  // ---- findings
  $("#b-findings").innerHTML = findings(rows, st, cs, sh).map((f) => `<li>${f}</li>`).join("");

  // ---- bars
  const gsel = $("#b-gate").value;
  const bars = (el, entries, cls = "") => {
    const max = Math.max(1e-9, ...entries.map((e) => Math.max(e.v, e.c || 0)));
    el.innerHTML = entries.map((e) => `<div class="bar ${e.key && gsel === e.key ? "sel" : ""}" data-key="${esc(e.key || "")}" data-tip="${esc(e.tip || "")}"><span>${esc(e.label)}</span>
      <span class="track"><span class="fill ${cls}" style="width:${100 * e.v / max}%"></span>${isNum(e.c) ? `<span class="cmp" style="left:${100 * e.c / max}%" title="${esc(S.cmp ? S.cmp.id : "")}"></span>` : ""}</span>
      <span class="num">${e.txt}</span>${e.anchor ? info(e.anchor, "What this gate checks") : "<span></span>"}</div>`).join("") || `<div class="muted">none</div>`;
    $$(".bar[data-key]", el).forEach((b) => { if (!b.dataset.key) return; b.onclick = (ev) => { if (ev.target.closest("a")) return; $("#b-gate").value = $("#b-gate").value === b.dataset.key ? "" : b.dataset.key; S.shown = 100; renderBatch(); $("#b-table").scrollIntoView({ behavior: "smooth", block: "start" }); }; });
  };
  bars($("#b-gatebars"), S.run.gates.map((g) => ({ key: `f:${g}`, label: gateName(g), v: st.frames ? (st.gateFrames[g] || 0) / st.frames : 0, c: cs && cs.frames ? (cs.gateFrames[g] || 0) / cs.frames : null,
    txt: pct(st.frames ? (st.gateFrames[g] || 0) / st.frames : 0), anchor: "gate-" + g, tip: gateRef(g).checks })).sort((a, b) => b.v - a.v));
  bars($("#b-lapbars"), Object.keys({ ...st.lapGates, ...(cs ? cs.lapGates : {}) }).map((g) => ({ key: `l:${g}`, label: gateName(g), v: (st.lapGates[g] || 0) / Math.max(1, st.laps), c: cs ? (cs.lapGates[g] || 0) / Math.max(1, cs.laps) : null,
    txt: `${st.lapGates[g] || 0}`, anchor: "gate-" + g, tip: gateRef(g).checks })).sort((a, b) => b.v - a.v));
  bars($("#b-outbars"), Object.entries(st.outcomes).map(([k, v]) => ({ key: "", label: k, v: v / Math.max(1, st.n), txt: v.toLocaleString(), anchor: "outcome-" + k,
    tip: ((REF.outcomes.find((o) => o.id === k)) || {}).text })).sort((a, b) => b.v - a.v), "neutral");
  $$("#b-outbars .fill").forEach((f, i) => { if ($$("#b-outbars .bar")[i].textContent.includes("lap_complete")) f.classList.add("ok"); });

  // ---- histograms
  const laps = rows.filter((r) => typeof r.lap_passed === "boolean"), claps = crows ? crows.filter((r) => typeof r.lap_passed === "boolean") : null;
  histogram($("#h-fpr"), rows.map((r) => r.frame_pass_rate), { min: 0, max: 1, cmp: crows && crows.map((r) => r.frame_pass_rate), fmtX: (v) => pct(v, 0) });
  histogram($("#h-lap"), laps.map((r) => r.lap_score), { min: 0, max: 100, cmp: claps && claps.map((r) => r.lap_score), fmtX: (v) => fmt(v, 0) });
  histogram($("#h-ratio"), laps.map((r) => r.lap_ratio), { min: 0.8, max: 1.1, cmp: claps && claps.map((r) => r.lap_ratio), marker: 1, fmtX: (v) => fmt(v, 2) });
  histogram($("#h-ms"), rows.map((r) => r.plan_ms_max), { min: 0, max: Math.max(100, quant(rows.map((r) => r.plan_ms_max), 0.995) || 100), cmp: crows && crows.map((r) => r.plan_ms_max), marker: 100, fmtX: (v) => fmt(v, 0) });
  renderTable(rows);
}
function findings(rows, st, cs, sh) {
  const out = [], kmax = REF.config.kappa_max;
  if (!st.n) return ["No maps match the filters."];
  const fails = st.n - (st.outcomes.lap_complete || 0);
  if (!fails) out.push(`The car completed a lap on <b>all ${st.n.toLocaleString()}</b> maps.`);
  else {
    const illegal = rows.filter((r) => r.outcome !== "lap_complete" && r.legal === false).length;
    out.push(`<b>${fails}</b> of ${st.n.toLocaleString()} maps did not finish (${Object.entries(st.outcomes).filter(([k]) => k !== "lap_complete").map(([k, v]) => `${v} ${k}`).join(", ")})` +
      (illegal ? `; <b>${illegal}</b> of them are on illegal tracks.` : ".") + ` <a href="#" data-filter-outcome="notcomplete">Show them</a>.`);
  }
  const g = Object.entries(st.gateFrames).sort((a, b) => b[1] - a[1]).filter(([, c]) => c > 0).slice(0, 2);
  for (const [id, c] of g) {
    const r = gateRef(id);
    out.push(`<b>${esc(r.title)}</b> fails in <b>${pct(c / st.frames)}</b> of planning cycles. ${esc(r.cause || "")} ${info("gate-" + id)}`);
  }
  const lapK = rows.filter((r) => splitG(r.lap_failed_gates).includes("max_curvature"));
  if (lapK.length) {
    const track = lapK.filter((r) => (r.lap_centerline_max_abs_curvature || 0) > kmax).length;
    out.push(`<b>${lapK.length}</b> laps fail <b>Max curvature</b>; on <b>${track}</b> of them the track's own centerline is already tighter than κ_max = ${kmax} 1/m, so the track, not the planner, is the limit. ${lapK.length - track === 1 ? "The other <b>1</b> is" : `The other <b>${lapK.length - track}</b> are`} the planner's.`);
  }
  if (isNum(st.ratio)) out.push(st.ratio < 1 ? `Driven laps are <b>${pct(1 - st.ratio)}</b> faster than the centerline reference on average: the planner's line cuts corners.` : `Driven laps are <b>${pct(st.ratio - 1)}</b> slower than the centerline reference on average.`);
  const srcs = Object.entries(st.sources || {}).sort((a, b) => b[1] - a[1]);
  if (srcs.length > 1 && st.frames) out.push(`Path sources (the planner's internal modes): ${srcs.map(([k, v]) => `<b>${esc(k)}</b> ${pct(v / st.frames, v / st.frames < 0.01 ? 2 : 1)}`).join(", ")}.`);
  if (isNum(st.msP99)) out.push(st.msP99 < 100 ? `Planning stays within the 100 ms cycle budget (p99 of worst call ${fmt(st.msP99, 0)} ms, under parallel load).` : `Planning exceeds the 100 ms cycle budget on some maps (p99 of worst call <b>${fmt(st.msP99, 0)} ms</b>).`);
  if (cs) {
    const d = (a, b) => isNum(a) && isNum(b) ? 100 * (a - b) : null;
    out.push(cs.n ? `Compared with <b>${esc(S.cmp.id)}</b> on the ${cs.n.toLocaleString()} maps both runs evaluated: lap completion ${sign(d(sh.completion, cs.completion))} pp, lap pass ${sign(d(sh.lapPass, cs.lapPass))} pp, frame pass ${sign(d(sh.framePass, cs.framePass))} pp.`
      : `<b>${esc(S.cmp.id)}</b> shares no maps with the current selection, so nothing can be compared.`);
  }
  return out;
}
const sign = (v) => !isNum(v) ? "–" : `<b>${v >= 0 ? "+" : ""}${v.toFixed(1)}</b>`;
document.addEventListener("click", (e) => {
  const a = e.target.closest("[data-filter-outcome]"); if (!a) return;
  e.preventDefault(); $("#b-outcome").value = ""; $("#b-lap").value = "none"; S.shown = 100; renderBatch();
  $("#b-table").scrollIntoView({ behavior: "smooth" });
});
function columns() {
  const gsel = $("#b-gate").value;
  const cols = [
    { k: "map", l: "Map" },
    { k: "legal", l: "Track", tip: "FS track rules check" },
    { k: "outcome", l: "Outcome" },
    { k: "frame_pass_rate", l: "Frames pass", f: "pct", tip: "Share of this map's planning cycles that pass every gate" },
    { k: "frame_score_mean", l: "Frame score", f: 1 },
    { k: "worst_frame_failed", l: "Worst frame fails", tip: "Gates failed by the frame with the most failures" },
    { k: "lap_passed", l: "Lap" },
    { k: "lap_score", l: "Lap score", f: 1 },
    { k: "lap_ratio", l: "T_lap/T_ref", f: 3, tip: "Below 1 = faster than the centerline" },
    { k: "lap_failed_gates", l: "Lap fails" },
    { k: "lap_centerline_max_abs_curvature", l: "Track κ max", f: 3, tip: `Centerline curvature; above ${REF.config.kappa_max} the track itself breaks the curvature gate` },
    { k: "plan_ms_max", l: "Plan max ms", f: 1 },
  ];
  if (gsel.startsWith("f:")) cols.splice(4, 0, { k: "_gsel", l: `${gateName(gsel.slice(2))} frames`, f: "pct", tip: "Share of this map's frames failing the selected gate" });
  if (S.cmp) cols.splice(cols.length - 1, 0, { k: "_dlap", l: `Δ lap score`, f: 1, tip: `Lap score minus ${S.cmp.id}` }, { k: "_dfpr", l: "Δ frames pass", f: "pp", tip: `Frame pass rate minus ${S.cmp.id}` });
  return cols;
}
function renderTable(rows = filterRows(S.run.rows)) {
  const gsel = $("#b-gate").value, cols = columns();
  for (const r of rows) {
    r._gsel = gsel.startsWith("f:") && r.frames ? ((r.fails || {})[gsel.slice(2)] || 0) / r.frames : null;
    const c = S.cmp && S.cmp.byMap.get(r.map);
    r._dlap = c && isNum(r.lap_score) && isNum(c.lap_score) ? r.lap_score - c.lap_score : null;
    r._dfpr = c && isNum(r.frame_pass_rate) && isNum(c.frame_pass_rate) ? r.frame_pass_rate - c.frame_pass_rate : null;
  }
  let key = S.sortKey; if (!key || !cols.some((c) => c.k === key)) { key = gsel.startsWith("f:") ? "_gsel" : "frame_pass_rate"; S.sortAsc = key !== "_gsel"; }
  const dir = S.sortAsc ? 1 : -1;
  rows = [...rows].sort((a, b) => { const x = a[key], y = b[key]; if (x === y) return 0; if (x === null || x === undefined) return 1; if (y === null || y === undefined) return -1; return (x < y ? -1 : 1) * dir; });
  $("#b-count").textContent = `${rows.length.toLocaleString()} maps · sorted by ${(cols.find((c) => c.k === key) || {}).l} ${S.sortAsc ? "ascending" : "descending"} · click a row to replay it`;
  $("#b-table thead").innerHTML = "<tr>" + cols.map((c) => `<th data-k="${c.k}" class="${c.f ? "num" : ""} ${key === c.k ? "sorted" + (S.sortAsc ? " asc" : "") : ""}" ${c.tip ? `data-tip="${esc(c.tip)}"` : ""}>${esc(c.l)}</th>`).join("") + "<th></th></tr>";
  const plots = new Set(S.run.plots);
  const gl = (s) => esc(splitG(s).map(gateName).join(", "));
  const cell = (r, c) => {
    const v = r[c.k];
    switch (c.k) {
      case "map": return `<td class="mono">${esc(v)}</td>`;
      case "legal": return `<td>${v === false ? `<span class="pill warn" data-tip="${esc(r.violations)}">illegal</span>` : v ? `<span class="pill pass">legal</span>` : "–"}</td>`;
      case "outcome": return `<td>${v === "lap_complete" ? `<span class="pill pass">lap done</span>` : `<span class="pill fail" data-tip="${esc(r.detail)}">${esc(v)}</span>`}</td>`;
      case "lap_passed": return `<td>${v === true ? `<span class="pill pass">pass</span>` : v === false ? `<span class="pill fail">fail</span>` : `<span class="pill none">–</span>`}</td>`;
      case "worst_frame_failed": case "lap_failed_gates": return `<td>${gl(v)}</td>`;
    }
    if (c.f === "pct") return `<td class="num">${pct(v)}</td>`;
    if (c.f === "pp") return `<td class="num">${isNum(v) ? (v >= 0 ? "+" : "") + (100 * v).toFixed(1) : "–"}</td>`;
    if (c.k === "lap_centerline_max_abs_curvature") return `<td class="num" style="${isNum(v) && v > REF.config.kappa_max ? "color:var(--warn)" : ""}">${fmt(v, 3)}</td>`;
    return `<td class="num">${fmt(v, c.f)}</td>`;
  };
  $("#b-table tbody").innerHTML = rows.slice(0, S.shown).map((r) => `<tr data-map="${esc(r.map)}">${cols.map((c) => cell(r, c)).join("")}
    <td>${plots.has(r.map) ? `<button class="ghost small" data-plot="${esc(r.map)}">plot</button>` : ""}</td></tr>`).join("");
  $("#b-more").hidden = rows.length <= S.shown;
  $$("#b-table th[data-k]").forEach((th) => th.onclick = () => { if (S.sortKey === th.dataset.k) S.sortAsc = !S.sortAsc; else { S.sortKey = th.dataset.k; S.sortAsc = true; } renderTable(); });
  $$("#b-table tbody tr").forEach((tr) => tr.onclick = (e) => {
    const pb = e.target.closest("[data-plot]");
    if (pb) { $("#modal-img").src = `/api/plot?run=${encodeURIComponent(S.run.id)}&map=${encodeURIComponent(pb.dataset.plot)}`; $("#modal").hidden = false; return; }
    openInInspect(tr.dataset.map, true);
  });
}

// ============================================================================================ 3. inspect
const RUN = { view: null, map: null, sim: null, i: 0, mode: "frame", selGate: null, follow: true, timer: null,
  layers: { cones: true, track: true, centerline: true, trace: true, corridor: true, nodes: true, chains: false } };
const LAYER_DEF = [["cones", "Cones", "--yellow", "dot"], ["track", "True track boundaries", "--track", ""], ["centerline", "Track centerline", "--centerline", "dash"],
  ["trace", "Driven trace", "--trace", "dash"], ["corridor", "Claimed corridor (w_left/w_right)", "--corr-l", "dash"], ["nodes", "Planner nodes", "--nodes", "dot"],
  ["chains", "Planner's boundary chains", "--corr-r", "dash"]];
let runPicker;
function initInspect() {
  RUN.view = new MapView($("#r-canvas"));
  RUN.view.draw = drawRun;
  $("#r-layers").innerHTML = LAYER_DEF.map(([k, lab, c, sty]) => `<label><input type="checkbox" data-l="${k}" ${RUN.layers[k] ? "checked" : ""}><span class="sw ${sty}" style="background:var(${c});border-color:var(${c})"></span>${lab}</label>`).join("");
  $$("#r-layers input").forEach((cb) => cb.addEventListener("change", () => { RUN.layers[cb.dataset.l] = cb.checked; RUN.view.render(); }));
  $("#r-legend").innerHTML = [["--pass", "path: gates pass"], ["--fail", "path: gate fails"], ["--car", "car"], ["--blue", "blue cone (left)"], ["--yellow", "yellow cone (right)"], ["--orange-big", "start cones"]]
    .map(([c, t]) => `<span><span class="sw" style="background:var(${c})"></span>${t}</span>`).join("") + `<span><span class="sw dot" style="border:2px solid var(--fail);background:none"></span>failing points of the selected gate</span>`;
  runPicker = mapPicker({ sourceSel: $("#r-source"), search: $("#r-search"), list: $("#r-maplist"), onPick: pickRunMap });
  runPicker.loadSource();
  $("#r-go").addEventListener("click", simulate);
  $("#r-fit").addEventListener("click", () => fitRun());
  $("#r-follow").addEventListener("click", () => { RUN.follow = !RUN.follow; $("#r-follow").classList.toggle("on", RUN.follow); if (RUN.follow) { RUN.view.userMoved = false; setFrame(RUN.i); } });
  $$("#r-mode button").forEach((b) => b.addEventListener("click", () => setMode(b.dataset.mode)));
  $("#r-slider").addEventListener("input", (e) => setFrame(+e.target.value));
  $("#r-prev").addEventListener("click", () => setFrame(RUN.i - 1));
  $("#r-next").addEventListener("click", () => setFrame(RUN.i + 1));
  $("#r-nextfail").addEventListener("click", nextFail);
  $("#r-play").addEventListener("click", togglePlay);
  window.addEventListener("keydown", (e) => {
    if (!$("#page-inspect").classList.contains("active") || e.target.matches("input, select, textarea")) return;
    if (e.key === "ArrowRight") { setFrame(RUN.i + 1); e.preventDefault(); }
    else if (e.key === "ArrowLeft") { setFrame(RUN.i - 1); e.preventDefault(); }
    else if (e.key === " ") { togglePlay(); e.preventDefault(); }
    else if (e.key === "n" || e.key === "N") nextFail();
    else if (e.key === "f" || e.key === "F") fitRun();
  });
}
async function openInInspect(name, autoRun) {
  const { source } = await api(`/api/locate?map=${encodeURIComponent(name)}`);
  if (!source) { status(`map ${name} not found in any source`); return; }
  go("#inspect");
  await runPicker.select(source, name);
  if (autoRun) simulate();
}
async function pickRunMap(source, name) {
  stopPlay();
  RUN.sim = null; RUN.selGate = null; RUN.i = 0;
  $("#r-report").innerHTML = `<div class="empty muted">Press <b>Run planner</b> to simulate ${esc(name)}.</div>`;
  $("#r-runinfo").textContent = "";
  status("loading map…", true);
  let err = null;
  try { RUN.map = await api(`/api/map?source=${encodeURIComponent(source)}&map=${encodeURIComponent(name)}`); }
  catch (e) { err = e; RUN.map = null; } finally { status("", false); }
  if (err) { status(err.message); $("#r-runinfo").innerHTML = `<div class="muted" style="margin-top:8px">${esc(err.message)}</div>`; return; }
  const lg = RUN.map.legality;
  $("#r-mapinfo").innerHTML = `length ${fmt(RUN.map.length, 1)} m · ${RUN.map.cones.length} cones<br>` +
    (lg ? `${lg.legal ? `<span class="pill pass">legal track</span>` : `<span class="pill warn" data-tip="${esc(lg.violations)}">illegal track</span> ${info("legality")}<br><span class="small">${esc(splitG(lg.violations).join(", "))}</span>`}<br>min width ${fmt(lg.min_width, 2)} m · min outer radius ${fmt(lg.min_outer_radius, 2)} m` : "");
  setFrameUI(); drawRunCharts();
  fitRun();
}
async function simulate() {
  if (!RUN.map) {
    $("#r-runinfo").innerHTML = `<div class="muted" style="margin-top:8px">Pick a map from the list first.</div>`;
    return;
  }
  stopPlay();
  const btn = $("#r-go"); btn.disabled = true; btn.textContent = "Running… (~5 s)";
  status(`simulating ${RUN.map.name}…`, true);
  let err = null;
  try {
    RUN.sim = await api("/api/simulate", { source: $("#r-source").value, map: RUN.map.name, planner: $("#r-planner").value, config: $("#r-params").value,
      step: +$("#r-step").value, perception: perceptionOf("r") });
    RUN.map = RUN.sim.map;
  } catch (e) { err = e; RUN.sim = null; }
  finally { btn.disabled = false; btn.textContent = "Run planner"; status("", false); }
  if (err) {
    $("#r-runinfo").innerHTML = `<div style="margin-top:8px"><span class="pill fail">planner error</span></div><div class="muted">${esc(err.message)}</div>`;
    status(err.message);
    return;
  }
  const s = RUN.sim, st = s.stats, lap = s.lap;
  $("#r-runinfo").innerHTML = `<div style="margin-top:8px">${s.outcome === "lap_complete" ? `<span class="pill pass">lap complete</span>` : `<span class="pill fail">${esc(s.outcome)}</span>`}
    ${lap ? `<span class="pill ${lap.passed ? "pass" : "fail"}">lap ${lap.passed ? "pass" : "fail"} ${fmt(lap.score, 1)}</span>` : ""}</div>
    <div class="muted">${esc(s.detail || "")}</div>
    <div class="kv" style="margin-top:6px"><span class="k">frames passing</span><span class="v">${st.frame_pass}/${st.frames} (${pct(st.frames ? st.frame_pass / st.frames : null)})</span>
    <span class="k">mean frame score</span><span class="v">${fmt(st.frame_score_mean, 1)}</span>
    <span class="k">planner</span><span class="v">${esc(s.planner)} · ${esc(s.params)}</span>
    <span class="k">path sources</span><span class="v">${esc(Object.entries(st.sources || {}).map(([k, v]) => `${k} ${v}`).join(", "))}</span>
    <span class="k">plan time mean / max</span><span class="v">${fmt(st.plan_ms_mean, 1)} / ${fmt(st.plan_ms_max, 1)} ms</span></div>`;
  RUN.selGate = null;
  const firstFail = s.frames.findIndex((f) => !f.passed);
  RUN.view.userMoved = false;
  setMode(s.frames.length ? "frame" : "lap", false);
  setFrame(firstFail >= 0 ? firstFail : 0);
}
function setMode(m, redraw = true) {
  RUN.mode = m;
  $$("#r-mode button").forEach((b) => b.classList.toggle("on", b.dataset.mode === m));
  if (m === "lap") { stopPlay(); fitRun(); }
  if (redraw) { renderRunReport(); RUN.view.render(); drawRunCharts(); }
}
const frame = () => RUN.sim && RUN.sim.frames[RUN.i];
function setFrame(i) {
  if (!RUN.sim || !RUN.sim.frames.length) { setFrameUI(); renderRunReport(); RUN.view.render(); drawRunCharts(); return; }
  RUN.i = Math.max(0, Math.min(RUN.sim.frames.length - 1, i));
  if (RUN.mode !== "frame") setMode("frame", false);
  setFrameUI();
  const f = frame();
  if (RUN.follow && f && !RUN.view.userMoved) {
    if (RUN.view.scale < 6) RUN.view.scale = 9;
    RUN.view.center(f.pose[0] + 8 * Math.cos(f.pose[2]), f.pose[1] + 8 * Math.sin(f.pose[2]));
  }
  renderRunReport(); RUN.view.render(); drawRunCharts();
}
function setFrameUI() {
  const n = RUN.sim ? RUN.sim.frames.length : 0;
  const sl = $("#r-slider"); sl.max = Math.max(0, n - 1); sl.value = RUN.i; sl.disabled = !n;
  const f = frame();
  $("#r-frame").textContent = f ? `frame ${f.k} / ${n - 1} · ${f.src}` : "–";
}
function nextFail() {
  if (!RUN.sim) return;
  const fr = RUN.sim.frames;
  for (let d = 1; d <= fr.length; d++) { const j = (RUN.i + d) % fr.length; if (!fr[j].passed) { RUN.view.userMoved = false; setFrame(j); return; } }
}
const togglePlay = () => RUN.timer ? stopPlay() : startPlay();
function startPlay() {
  if (!RUN.sim || !RUN.sim.frames.length) return;
  RUN.view.userMoved = false; $("#r-play").textContent = "❚❚";
  RUN.timer = setInterval(() => { if (RUN.i >= RUN.sim.frames.length - 1) stopPlay(); else setFrame(RUN.i + 1); }, 100);
}
function stopPlay() { clearInterval(RUN.timer); RUN.timer = null; $("#r-play").textContent = "▶"; }
function fitRun() { const m = RUN.map; if (m) RUN.view.fit(boundsOf(m.left, m.right, m.cones, RUN.sim ? RUN.sim.trace : [])); }
function drawRun(g, v) {
  const m = RUN.map, L = RUN.layers;
  drawTrack(g, v, m, L);
  if (!m) return;
  if (m.start && !RUN.sim) v.car(g, m.start, css("--muted"));
  const sim = RUN.sim; if (!sim) return;
  if (L.trace) v.line(g, sim.trace, css("--trace"), 1.2, RUN.mode === "frame" ? [2, 3] : null);
  if (RUN.mode === "lap") {
    const lap = sim.lap;
    if (lap && lap.geom) { drawTrajectory(g, v, lap.geom, failSetOf(lap), 3); gateHighlight(g, v, lap.gates.find((x) => x.name === RUN.selGate) || (RUN.selGate ? null : lap.gates.find((x) => !x.passed)), lap.geom, m); }
    return;
  }
  const f = frame(); if (!f) return;
  if (L.chains) { v.line(g, f.left, css("--corr-l"), 1, [6, 3]); v.line(g, f.right, css("--corr-r"), 1, [6, 3]); }
  if (L.corridor && f.geom.p_left) { v.line(g, f.geom.p_left, css("--corr-l"), 1.3, [3, 3]); v.line(g, f.geom.p_right, css("--corr-r"), 1.3, [3, 3]); }
  drawTrajectory(g, v, f.geom, failSetOf(f));
  if (L.nodes) v.dots(g, f.nodes, css("--nodes"), 2.6);
  gateHighlight(g, v, f.gates.find((x) => x.name === RUN.selGate) || (RUN.selGate ? null : f.gates.find((x) => !x.passed)), f.geom, m);
  v.car(g, f.pose, css("--car"));
}
function renderRunReport() {
  const el = $("#r-report");
  if (!RUN.sim) return;
  const onGate = (name) => { RUN.selGate = RUN.selGate === name ? null : name; renderRunReport(); RUN.view.render(); };
  if (RUN.mode === "lap") {
    const lap = RUN.sim.lap;
    if (!lap) { el.innerHTML = `<div class="panel"><b>No lap report</b><p class="muted">The car did not complete a lap: ${esc(RUN.sim.outcome)}. ${esc(RUN.sim.detail || "")}</p></div>`; return; }
    const extra = `<div class="kv" style="margin-top:8px"><span class="k">lap time / centerline time</span><span class="v">${fmt(lap.t_lap, 2)} / ${fmt(lap.t_ref, 2)} s</span>
      <span class="k" data-tip="If this is above κ_max the track itself breaks the curvature gate">track centerline max |κ|</span><span class="v">${fmt(lap.centerline_max_abs_curvature, 3)}</span></div>
      <div class="explain">The driven trace from 20 m after the start line, one lap long, closed with a smoothing spline and scored as a racing line.</div>`;
    renderReport(el, lap, { title: "Whole lap · trackdrive_lap2", kind: "lap", extra, selGate: RUN.selGate, onGate });
    return;
  }
  const f = frame(); if (!f) { el.innerHTML = `<div class="panel"><b>No frames</b><p class="muted">${esc(RUN.sim.outcome)}: ${esc(RUN.sim.detail || "")}</p></div>`; return; }
  const rep = { passed: f.passed, score: f.score, profile: "autocross_lap1", gates: f.gates, metrics: f.metrics, score_breakdown: f.breakdown };
  const extra = `<div class="kv" style="margin-top:8px"><span class="k">path source</span><span class="v">${esc(f.src)} · ${f.nodes.length} points · ${fmt(f.ms, 1)} ms</span>
    <span class="k">cones seen</span><span class="v">${f.cones_seen}</span>
    ${Object.entries(f.info || {}).map(([k, v]) => `<span class="k">${esc(k)}</span><span class="v">${esc(typeof v === "number" ? fmt(v, Number.isInteger(v) ? 0 : 3) : JSON.stringify(v))}</span>`).join("")}
    <span class="k">car pose x, y, yaw</span><span class="v">${fmt(f.pose[0], 1)}, ${fmt(f.pose[1], 1)}, ${fmt(f.pose[2], 2)}</span></div>`;
  renderReport(el, rep, { title: `Planning cycle ${f.k} · autocross_lap1`, extra, selGate: RUN.selGate, onGate });
}
function drawRunCharts() {
  if (!$("#page-inspect").classList.contains("active")) return;
  const sim = RUN.sim, fr = sim ? sim.frames : [];
  lineChart($("#r-strip"), {
    x: fr.map((f) => f.k), ymin: 0, ymax: 100,
    series: [{ y: fr.map((f) => f.score_if_passed), color: css("--muted"), label: "score ignoring gates" }, { y: fr.map((f) => f.passed ? f.score : null), color: css("--pass"), width: 2, label: "score (passing frames)" }],
    markers: fr.filter((f) => !f.passed).map((f) => ({ x: f.k, color: css("--fail") })),
    cursor: RUN.mode === "frame" && frame() ? frame().k : null,
    onClick: (k) => { const j = fr.findIndex((f) => f.k >= Math.round(k)); RUN.view.userMoved = false; setFrame(j < 0 ? fr.length - 1 : j); },
  });
  const src = RUN.mode === "lap" ? (sim && sim.lap) : frame();
  const geom = src && src.geom, gates = src && src.gates;
  const kmax = gates ? (gates.find((g) => g.name === "max_curvature") || {}).limit : null;
  lineChart($("#r-kchart"), { x: geom ? geom.s : [], xlabel: "m", series: geom ? [{ y: geom.kappa, color: css("--accent"), label: "κ [1/m]" }] : [],
    hlines: kmax ? [{ y: kmax, color: css("--fail"), label: "κ_max" }, { y: -kmax, color: css("--fail") }] : [] });
  lineChart($("#r-wchart"), { x: geom ? geom.s : [], xlabel: "m", ymin: 0,
    series: geom ? [{ y: geom.w_left.map((v) => v < 0 ? null : v), color: css("--corr-l"), label: "claimed left" }, { y: geom.w_right.map((v) => v < 0 ? null : v), color: css("--corr-r"), label: "claimed right" },
      { y: geom.w_left_true, color: css("--corr-l"), dash: [3, 3], label: "true left" }, { y: geom.w_right_true, color: css("--corr-r"), dash: [3, 3], label: "true right" }] : [] });
}
window.addEventListener("resize", () => { drawRunCharts(); if (S.run && $("#page-results").classList.contains("active")) renderBatch(); });

// ============================================================================================ 4. evaluate
const EV = { view: null, map: null, rep: null, selGate: null, pick: null };
function initEval() {
  EV.view = new MapView($("#e-canvas"));
  EV.view.draw = (g, v) => {
    drawTrack(g, v, EV.map, { cones: true, track: true, centerline: true });
    if (!EV.rep || !EV.rep.geom) return;
    const gm = EV.rep.geom;
    if (gm.p_left) { v.line(g, gm.p_left, css("--corr-l"), 1.3, [3, 3]); v.line(g, gm.p_right, css("--corr-r"), 1.3, [3, 3]); }
    drawTrajectory(g, v, gm, failSetOf(EV.rep));
    gateHighlight(g, v, EV.rep.gates.find((x) => x.name === EV.selGate) || (EV.selGate ? null : EV.rep.gates.find((x) => !x.passed)), gm, EV.map);
  };
  mapPicker({ sourceSel: $("#e-source"), search: $("#e-search"), list: $("#e-maplist"), onPick: async (source, name) => {
    EV.pick = { source, map: name };
    EV.map = await api(`/api/map?source=${encodeURIComponent(source)}&map=${encodeURIComponent(name)}`);
    $("#e-title").textContent = name; EV.rep = null; EV.view.fit(boundsOf(EV.map.left, EV.map.right, EV.map.cones));
  } }).loadSource();
  $("#e-fit").addEventListener("click", () => EV.view.fit(boundsOf(EV.map ? EV.map.cones : [], EV.rep && EV.rep.geom ? EV.rep.geom.xy : [])));
  $("#e-go").addEventListener("click", runEval);
}
async function runEval() {
  status("evaluating…", true);
  try {
    const traj = await readFile($("#e-traj"));
    if (!traj) throw new Error("choose a trajectory.json");
    const body = { trajectory: traj, prev: await readFile($("#e-prev")), profile: $("#e-profile").value };
    const c = $("#e-closed").value; if (c) body.closed = c === "1";
    const cones = await readFile($("#e-cones"));
    if (cones) { body.cones = cones; body.track = await readFile($("#e-track")); }
    else if (EV.pick) Object.assign(body, EV.pick);
    else throw new Error("pick a map or upload cones.json");
    const r = await api("/api/evaluate", body);
    EV.map = r.map; EV.rep = r.report; EV.selGate = null;
    $("#e-title").textContent = cones ? "uploaded cones" : r.map.name;
    renderEval();
    EV.view.fit(boundsOf(EV.map.cones, EV.rep.geom ? EV.rep.geom.xy : []));
    status("", false);
  } catch (e) { status("", false); status(e.message); }
}
function renderEval() {
  renderReport($("#e-report"), EV.rep, { title: `Uploaded trajectory · ${EV.rep.profile}`, selGate: EV.selGate,
    onGate: (n) => { EV.selGate = EV.selGate === n ? null : n; renderEval(); EV.view.render(); } });
  const gm = EV.rep.geom || {};
  const kmax = (EV.rep.gates.find((g) => g.name === "max_curvature") || {}).limit;
  lineChart($("#e-kchart"), { x: gm.s || [], xlabel: "m", series: gm.kappa ? [{ y: gm.kappa, color: css("--accent"), label: "κ [1/m]" }] : [], hlines: kmax ? [{ y: kmax, color: css("--fail"), label: "κ_max" }, { y: -kmax, color: css("--fail") }] : [] });
  lineChart($("#e-vchart"), { x: gm.s || [], xlabel: "m", ymin: 0, series: gm.v_profile ? [{ y: gm.v_profile, color: css("--pass"), label: "v [m/s]" }] : [] });
}

// ============================================================================================ reference
let refBuilt = false;
function renderReference(anchor) {
  if (!refBuilt && REF) { buildReference(); refBuilt = true; }
  setTimeout(() => {
    const el = anchor && document.getElementById("ref-" + anchor);
    if (el) { window.scrollTo({ top: el.getBoundingClientRect().top + window.scrollY - 58, behavior: "smooth" }); el.classList.remove("flash"); void el.offsetWidth; el.classList.add("flash"); }
    else window.scrollTo(0, 0);
  }, 60);
}
function buildReference() {
  const c = REF.config, sim = REF.sim || {}, veh = sim.vehicle || REF.vehicle_default;
  const toc = [["overview", "How evaluation works"], ["verdict", "Verdict & score"], ["gates", "Hard gates", REF.gates.map((g) => ["gate-" + g.id, g.title])],
    ["score", "Score penalties"], ["profiles", "Profiles"], ["metrics", "Soft metrics", REF.metrics.map((g, i) => ["mgroup-" + i, g.group])],
    ["sim", "Closed-loop simulation"], ["interface", "Planner interface"], ["outcomes", "Outcomes"], ["legality", "Track legality"], ["config", "All parameters"]];
  $("#ref-toc").innerHTML = toc.map(([id, t, subs]) => `<a href="#ref/${id}">${esc(t)}</a>` + (subs || []).map(([sid, st]) => `<a class="sub" href="#ref/${sid}">${esc(st)}</a>`).join("")).join("");
  const sec = (id, title, body) => `<section id="ref-${id}"><h2>${title}</h2>${body}</section>`;
  const profs = Object.keys(REF.profiles);
  let h = "";
  h += sec("overview", "How evaluation works", `
    <p>The evaluator judges a <b>trajectory</b>: points every <code>ds</code> metres with position, heading <code>yaw</code>, curvature <code>κ</code>, and the corridor the planner believes is free on each side (<code>w_left</code>, <code>w_right</code>; −1 = unknown). The corridor is <i>implicit</i>: its edges are the points offset by the widths along the left normal.</p>
    <div class="pipeline">${pipelineHTML()}</div>
    <p>Two levels are scored in a closed-loop run:</p>
    <ul><li><b>Frame</b> — every planning cycle's local path (about 20 m ahead), with the safety-first profile <code>${esc(sim.frame_profile || "autocross_lap1")}</code>. Answers “is each output the planner sends valid?”.</li>
    <li><b>Lap</b> — the line the car actually drove for one lap, smoothed into a closed loop, with the racing profile <code>${esc(sim.lap_profile || "trackdrive_lap2")}</code>. Answers “is the resulting line good?”.</li></ul>`);
  h += sec("verdict", "Verdict & score", `
    <div class="formula">passed = every applicable hard gate passes
score  = passed ? clamp(100 − Σ penalties, 0, 100) : 0
score_if_passed = clamp(100 − Σ penalties, 0, 100)   (shown as "ignoring gates")</div>
    <p><b>Hard gates</b> are pass/fail: one failure makes the trajectory unusable, so the score drops to 0. <b>Soft metrics</b> grade usable trajectories; five of them feed weighted <b>penalties</b> subtracted from 100.</p>`);
  h += sec("gates", "Hard gates", `<p>A gate is <i>not applicable</i> (–) when its inputs are missing, e.g. containment without a ground-truth track, or the seam on an open path. On the map, failing points are circled when you select a gate.</p>` +
    REF.gates.map((g) => `<div class="gatecard" id="ref-gate-${g.id}"><h3>${esc(g.title)} <code>${g.id}</code></h3>
      <dl><dt>Checks</dt><dd>${esc(g.checks)}</dd><dt>Rule</dt><dd>${esc(g.rule)}</dd><dt>Limit</dt><dd><b>${esc(g.limit)}</b></dd>
      <dt>Why</dt><dd>${esc(g.why)}</dd><dt>Typical cause</dt><dd>${esc(g.cause)}</dd><dt>Marked on map</dt><dd>${esc(g.marks)}</dd></dl></div>`).join(""));
  h += sec("score", "Score penalties", `
    <table><thead><tr><th>Penalty</th><th>Formula</th>${profs.map((p) => `<th class="num">${esc(p)}</th>`).join("")}</tr></thead><tbody>` +
    REF.score_terms.map((t) => `<tr><td><b>${t.id}</b></td><td><code>${esc(t.formula)}</code></td>${profs.map((p) => `<td class="num">${fmt(REF.profiles[p][t.weight], 1)}</td>`).join("")}</tr>`).join("") +
    `<tr><td>α / β / γ</td><td>inside the boundary penalty</td>${profs.map((p) => `<td class="num">${fmt(REF.profiles[p].alpha, 1)} / ${fmt(REF.profiles[p].beta, 1)} / ${fmt(REF.profiles[p].gamma, 1)}</td>`).join("")}</tr></tbody></table>
    <p class="muted small">Example: a frame with dκ/ds RMS = 0.1 1/m² loses 0.1 × ${fmt(REF.profiles[profs[0]].w2_dkappa, 0)} = ${fmt(0.1 * REF.profiles[profs[0]].w2_dkappa, 1)} points under ${esc(profs[0])}.</p>`);
  h += sec("profiles", "Profiles", profs.map((p) => `<p><b><code>${esc(p)}</code></b> — ${esc(REF.profile_text[p] || "")}</p>`).join("") +
    `<p class="muted small">Weights are in the table above. A config file can override any weight or limit.</p>`);
  h += sec("metrics", "Soft metrics", REF.metrics.map((g, i) => `<h3 id="ref-mgroup-${i}" style="margin-top:12px">${esc(g.group)}</h3>
    <table><thead><tr><th>Metric</th><th>Meaning</th><th>Unit</th><th>Better</th><th>Penalty</th></tr></thead><tbody>` +
    g.items.map((m) => `<tr id="ref-metric-${m.id}"><td><code>${m.id}</code></td><td>${esc(m.text)}</td><td>${esc(m.unit)}</td><td>${esc(m.better)}</td><td>${esc(m.score || "")}</td></tr>`).join("") + `</tbody></table>`).join(""));
  h += sec("sim", "Closed-loop simulation", `
    <ul>
      <li><b>Perception</b>: by default perfect: the planner sees every map cone within its sense range (TH11: its <code>max_cone_distance_m</code>, 55 m; others declare their own, else 55 m) with correct colours. A run can add a limited field of view, position noise, missed cones and unknown colours (fresh random draw each frame, seeded).</li>
      <li><b>Planner</b>: any class in <code>planners/</code> (see <a href="#ref/interface">Planner interface</a>). Planners are ROS 2 nodes run as built (TH11: <code>path_plan_autox_node</code>, beam search + IT fallback) under simulated time, one cycle per /clock tick.</li>
      <li><b>Path</b>: the planner's path points ahead of the car (outside ±1.2 rad behind, ≥ 2 m away) are joined to the car with a cubic spline clamped to its heading, then resampled every ${sim.ds ?? 0.5} m. <b>No</b> further smoothing is applied: this judges the planner's raw output.</li>
      <li><b>Widths</b>: rays from each path point to the left/right boundaries the planner returned (or its per-point widths); −1 (unknown) where it returned none, which makes the corridor gates not applicable.</li>
      <li><b>Vehicle</b>: an ideal tracker moves ${sim.step ?? 1} m along the path per cycle (10 Hz → ${10 * (sim.step ?? 1)} m/s), then the planner runs again.</li>
      <li><b>Lap</b>: after one track length the car drives ${sim.lap_window_offset ?? 20} m more; the trace from ${sim.lap_window_offset ?? 20} m to ${sim.lap_window_offset ?? 20} m + length is closed with a periodic smoothing spline. T_ref is the same pipeline on the true centerline.</li>
      <li><b>Velocity profile</b> for lap time: v_max ${fmt(veh.v_max, 0)} m/s, lateral ${fmt(veh.a_lat_max, 0)} m/s², accel ${fmt(veh.a_accel, 0)} m/s², brake ${fmt(veh.a_brake, 0)} m/s² (TH11 profiler “stable” limits).</li>
      <li><b>Frame lap time</b>: frames are ~20 m local paths, so t_lap ≪ t_ref and the lap-time penalty is 0 per frame.</li>
    </ul>`);
  h += sec("interface", "Planner interface", `
    <p>Every planner is a class in <code>planners/</code> (a <code>Ros2NodePlanner</code>); it is found automatically by its <code>name</code>. Each cycle the simulator calls <code>plan(obs)</code>, which the adapter turns into ROS messages:</p>
    <div class="formula">Observation: x, y, yaw          car pose (world frame, m, rad)
             cones (N,2), colors (N,)   visible cones; 1 blue, 2 yellow, 3 small orange, 4 big orange, 0 unknown
             t, frame, speed

PlanResult:  path (M,2)            required: points to follow, in driving order
             left (K,2), right     optional: boundaries you believe in → enables corridor gates
             w_left, w_right (M,)  optional alternative: per-point free width
             source                label of the internal mode (counted in results)
             ms, info              planning time override, extra values shown per frame</div>
    <ul><li><b>ROS 2 node</b>: test the built node as is with a subclass of <code>Ros2NodePlanner</code> (copy <code>planners/th11.py</code>): cones and the car TF go in on its topics, /clock advances one timer period per cycle, its path topic is read back. Each worker uses a private ROS domain (101+, localhost only), so a running car stack is not affected.</li>
      <li>Quick test: <code>.venv/bin/python -m sim.check &lt;name&gt;</code>. Batch: <code>python -m sim.run_eval --planner &lt;name&gt;</code> or the Run page.</li></ul>
    <p>Returning boundaries matters: without them the corridor gates (width plausibility, cone intrusion, normal folding) and corridor-accuracy metrics are not applicable, so the planner is judged on path geometry and safety only.</p>`);
  h += sec("outcomes", "Outcomes", `<table><tbody>${REF.outcomes.map((o) => `<tr id="ref-outcome-${o.id}"><td><code>${o.id}</code></td><td>${esc(o.text)}</td></tr>`).join("")}</tbody></table>`);
  h += sec("legality", "Track legality", `<p>Maps are checked against the Formula Student track rules before evaluation; datasets under <code>datasets/</code> contain only legal maps. Results tables mark illegal maps so they can be excluded.</p>
    <table><tbody>${REF.legality.map((l) => `<tr id="ref-legal-${l.id}"><td><code>${esc(l.id)}</code></td><td>${esc(l.text)}</td></tr>`).join("")}</tbody></table>
    <p class="muted small">Note: a legal hairpin (outer radius ≥ 4.5 m, width ≥ 3 m) can have a centerline radius near 3 m, i.e. κ ≈ 0.33 &gt; κ_max ${c.kappa_max}. Such laps fail the curvature gate because of the track; the results page separates them.</p>`);
  h += sec("config", "All parameters", `<p>Evaluator defaults (<code>EvalConfig</code>); the simulation overrides <code>vehicle</code> and uses <code>ray_length</code> 10 m for frames.</p>
    <table><tbody>${Object.entries(c).map(([k, v]) => `<tr><td><code>${esc(k)}</code></td><td class="mono">${esc(Array.isArray(v) ? v.join(" – ") : v)}</td></tr>`).join("")}
    ${Object.entries(veh).map(([k, v]) => `<tr><td><code>vehicle.${esc(k)}</code></td><td class="mono">${esc(v)}</td></tr>`).join("")}</tbody></table>`);
  $("#ref-body").innerHTML = h;
}

matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => { RUN.view.render(); EV.view.render(); drawRunCharts(); if (EV.rep) renderEval(); if (S.run) renderBatch(); });
init().catch((e) => status(`init failed: ${e.message}`));
