/* Sliding-bearing groove-angle selection page — vanilla JS, no build step. */
"use strict";

const MAX_COND = 6;
const $ = (id) => document.getElementById(id);
const SVG_NS = "http://www.w3.org/2000/svg";

const state = {
  conditions: [
    { W: 2.0, U: 1.0 },
    { W: 4.0, U: 0.5 },
  ],
  hMin: 0.1,
  slots: [],
  analysis: null,
  slotStatus: [],
  theta: 0,
  condIndex: 0,
  inspect: null,
  busy: false,
};

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------
async function api(path, body, method = "POST") {
  const opts = { method, headers: { "Content-Type": "application/json" } };
  if (body !== undefined) opts.body = JSON.stringify(body);
  const resp = await fetch(path, opts);
  let data = null;
  try { data = await resp.json(); } catch (_) { /* non-json */ }
  if (!resp.ok || (data && data.ok === false)) {
    throw new Error((data && data.error) || `HTTP ${resp.status}`);
  }
  return data;
}

// ---------------------------------------------------------------------------
// Small geometry / formatting helpers
// ---------------------------------------------------------------------------
const rad = (d) => (d * Math.PI) / 180;
const norm360 = (a) => ((a % 360) + 360) % 360;
const fmt = (v, n = 3) => (Number.isFinite(v) ? Number(v).toFixed(n) : "—");

function polar(angleDeg, r, c = 210) {
  const a = rad(angleDeg);
  return [c + r * Math.sin(a), c - r * Math.cos(a)];
}

function arcPath(startDeg, lenDeg, r) {
  if (lenDeg >= 359.999) {
    const [x, y] = polar(0, r);
    return `M ${x} ${y} A ${r} ${r} 0 1 1 ${210 - r} ${210} A ${r} ${r} 0 1 1 ${x} ${y}`;
  }
  const [x0, y0] = polar(startDeg, r);
  const [x1, y1] = polar(startDeg + lenDeg, r);
  const large = lenDeg > 180 ? 1 : 0;
  return `M ${x0.toFixed(2)} ${y0.toFixed(2)} A ${r} ${r} 0 ${large} 1 ${x1.toFixed(2)} ${y1.toFixed(2)}`;
}

// Split a (possibly wrapping) arc {start_deg,length_deg} into linear [a,b] pieces.
function linearPieces(arc) {
  const s = arc.start_deg, e = s + arc.length_deg;
  if (e <= 360 + 1e-9) return [[s, Math.min(360, e)]];
  return [[s, 360], [0, e - 360]];
}

function angleInArcs(ang, arcs) {
  const a = norm360(ang);
  for (const arc of arcs || []) {
    const s = arc.start_deg, e = s + arc.length_deg;
    if (e <= 360 + 1e-9) {
      if (a >= s - 1e-6 && a <= e + 1e-6) return true;
    } else if (a >= s - 1e-6 || a <= e - 360 + 1e-6) return true;
  }
  return false;
}

function slotStatuses(slots, analysis) {
  const arcs = (analysis?.conditions || []).map((c) => c.arcs || []);
  return (slots || []).map((s) => {
    const causes = [];
    arcs.forEach((a, i) => { if (!angleInArcs(s.theta_g_deg, a)) causes.push(i); });
    return { ...s, valid: causes.length === 0, causes };
  });
}

function colormap(t) {
  const stops = [
    [11, 18, 32], [29, 78, 216], [6, 182, 212],
    [34, 197, 94], [234, 179, 8], [239, 68, 68],
  ];
  t = Math.max(0, Math.min(1, t));
  const x = t * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(x));
  const f = x - i;
  const a = stops[i], b = stops[i + 1];
  return `rgb(${Math.round(a[0] + (b[0] - a[0]) * f)},${Math.round(a[1] + (b[1] - a[1]) * f)},${Math.round(a[2] + (b[2] - a[2]) * f)})`;
}

// ---------------------------------------------------------------------------
// Condition rows
// ---------------------------------------------------------------------------
function renderCondRows() {
  const wrap = $("condRows");
  wrap.innerHTML = "";
  state.conditions.forEach((c, i) => {
    const row = document.createElement("div");
    row.className = "cond-row";
    row.innerHTML = `
      <div class="cond-idx">${i + 1}</div>
      <div>
        <label>载荷 W</label>
        <input type="number" class="inp-W" min="0.0001" step="any" value="${c.W}">
      </div>
      <div>
        <label>转速 U</label>
        <input type="number" class="inp-U" min="0.0001" step="any" value="${c.U}">
      </div>
      <button class="icon-btn del-cond" title="删除该工况" type="button" ${state.conditions.length <= 1 ? "disabled" : ""}>✕</button>`;
    row.querySelector(".del-cond").addEventListener("click", () => {
      if (state.conditions.length <= 1) return;
      state.conditions.splice(i, 1);
      renderCondRows();
      markDirty();
    });
    row.querySelectorAll("input").forEach((inp) => inp.addEventListener("input", markDirty));
    wrap.appendChild(row);
  });
  $("addCondBtn").disabled = state.conditions.length >= MAX_COND;
}

function readConditionsFromForm() {
  const rows = [...$("condRows").querySelectorAll(".cond-row")];
  const conds = [];
  for (const row of rows) {
    const W = parseFloat(row.querySelector(".inp-W").value);
    const U = parseFloat(row.querySelector(".inp-U").value);
    if (!(W > 0) || !(U > 0)) throw new Error("每个工况的 W、U 都必须是正数");
    conds.push({ W, U });
  }
  const hMin = parseFloat($("hMinInput").value);
  if (!(hMin > 0)) throw new Error("膜厚下限必须为正数");
  return { conds, hMin };
}

function markDirty() {
  const msg = $("analyzeMsg");
  if (state.analysis) {
    msg.className = "msg";
    msg.textContent = "工况或膜厚下限已修改，点击“计算可行 θg 集合”刷新结果与槽位状态。";
  }
}

// ---------------------------------------------------------------------------
// Segments list + linear bar
// ---------------------------------------------------------------------------
function renderSegments() {
  const list = $("segList");
  const bar = $("angleBar");
  list.innerHTML = "";
  bar.innerHTML = "";
  const segs = state.analysis?.segments || [];
  if (!segs.length) {
    list.innerHTML = `<p class="muted">当前工况组合下没有可行的 θg 集合（所有工况无法同时满足约束）。</p>`;
  }
  segs.forEach((s, idx) => {
    const pieces = linearPieces(s);
    const item = document.createElement("div");
    item.className = "seg-item" + (s.length_deg >= 359.999 ? " full" : "");
    const rangeText = pieces.map(([a, b]) => `[${a.toFixed(2)}°, ${b.toFixed(2)}°]`).join("　");
    item.innerHTML = `
      <span class="seg-range">段 ${idx + 1}：${rangeText}</span>
      <span class="seg-meta">弧长 ${s.length_deg.toFixed(2)}°${s.wraps ? "（跨 0°）" : ""}</span>`;
    item.addEventListener("click", () => {
      const [a, b] = pieces[0];
      selectTheta(norm360((a + b) / 2));
    });
    list.appendChild(item);

    pieces.forEach(([a, b]) => {
      const d = document.createElement("div");
      d.className = "bar-piece";
      d.style.left = `${(a / 360) * 100}%`;
      d.style.width = `${((b - a) / 360) * 100}%`;
      d.addEventListener("click", (ev) => {
        ev.stopPropagation();
        const rect = bar.getBoundingClientRect();
        selectTheta(norm360(((ev.clientX - rect.left) / rect.width) * 360));
      });
      bar.appendChild(d);
    });
  });
  renderBarMarkers();
}

function renderBarMarkers() {
  const bar = $("angleBar");
  // Remove only markers; bar pieces (.bar-piece) are owned by renderSegments.
  bar.querySelectorAll(".bar-marker,.bar-slot").forEach((n) => n.remove());
  const sel = document.createElement("div");
  sel.className = "bar-marker";
  sel.style.left = `${(state.theta / 360) * 100}%`;
  sel.title = `当前 θg=${state.theta.toFixed(2)}°`;
  bar.appendChild(sel);
  (state.slotStatus.length ? state.slotStatus : state.slots).forEach((s) => {
    const dot = document.createElement("div");
    const status = state.slotStatus.find((x) => x.id === s.id);
    dot.className = "bar-slot";
    dot.style.left = `${(s.theta_g_deg / 360) * 100}%`;
    dot.style.background = status ? (status.valid ? "#16a34a" : "#dc2626") : "#94a3b8";
    dot.title = `槽位 ${s.theta_g_deg.toFixed(1)}°`;
    dot.addEventListener("click", (ev) => { ev.stopPropagation(); selectTheta(s.theta_g_deg); });
    bar.appendChild(dot);
  });
}

// ---------------------------------------------------------------------------
// Ring SVG
// ---------------------------------------------------------------------------
function svgEl(name, attrs = {}) {
  const n = document.createElementNS(SVG_NS, name);
  for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
  return n;
}

function renderRingTicks() {
  const g = $("ringTicks");
  g.innerHTML = "";
  for (let a = 0; a < 360; a += 10) {
    const major = a % 30 === 0;
    const [x1, y1] = polar(a, major ? 186 : 190);
    const [x2, y2] = polar(a, 195);
    g.appendChild(svgEl("line", { x1: x1.toFixed(1), y1: y1.toFixed(1), x2: x2.toFixed(1), y2: y2.toFixed(1),
      class: major ? "tick-major" : "tick-minor" }));
    if (major) {
      const [lx, ly] = polar(a, 207);
      const t = svgEl("text", { x: lx.toFixed(1), y: (ly + 4).toFixed(1), "text-anchor": "middle", class: "tick-label" });
      t.textContent = `${a}°`;
      g.appendChild(t);
    }
  }
}

function renderRing() {
  const feasG = $("feasArcs");
  const cavG = $("cavArcs");
  const groG = $("grooveMarker");
  const slotG = $("slotMarkers");
  feasG.innerHTML = ""; cavG.innerHTML = ""; groG.innerHTML = ""; slotG.innerHTML = "";

  (state.analysis?.segments || []).forEach((s) => {
    feasG.appendChild(svgEl("path", { d: arcPath(s.start_deg, s.length_deg, 150), class: "feas-arc" }));
  });

  // Selected condition cavitation regions.
  const cond = state.inspect?.conditions?.[state.condIndex];
  (cond?.cavitation || []).forEach((r) => {
    cavG.appendChild(svgEl("path", { d: arcPath(r.start_deg, Math.min(359.9, r.length_deg), 128), class: "cav-arc" }));
  });

  // Groove marker at current theta (half angular width 0.1 rad = 5.7296°).
  const halfDeg = 0.1 * 180 / Math.PI;
  const a0 = state.theta - halfDeg, a1 = state.theta + halfDeg;
  const [w0x, w0y] = polar(a0, 160), [w1x, w1y] = polar(a1, 160);
  const [w2x, w2y] = polar(a1, 172), [w3x, w3y] = polar(a0, 172);
  groG.appendChild(svgEl("path", {
    d: `M ${w0x} ${w0y} A 160 160 0 0 1 ${w1x} ${w1y} L ${w2x} ${w2y} A 172 172 0 0 0 ${w3x} ${w3y} Z`,
    class: "groove-wedge",
  }));
  const [gx0, gy0] = polar(state.theta, 108), [gx1, gy1] = polar(state.theta, 176);
  groG.appendChild(svgEl("line", { x1: gx0, y1: gy0, x2: gx1, y2: gy1, class: "groove-line" }));
  const gt = svgEl("text", { x: polar(state.theta, 96)[0], y: polar(state.theta, 96)[1] + 4,
    "text-anchor": "middle", class: "tick-label", fill: "#1d4ed8", "font-weight": "700" });
  gt.textContent = `θg=${state.theta.toFixed(1)}°`;
  groG.appendChild(gt);

  // Saved slot markers.
  const statuses = state.slotStatus.length ? state.slotStatus : state.slots.map((s) => ({ ...s, valid: null }));
  statuses.forEach((s) => {
    const [x, y] = polar(s.theta_g_deg, 172);
    const dot = svgEl("circle", { cx: x, cy: y, r: 7, class: "slot-dot",
      fill: s.valid === true ? "#16a34a" : s.valid === false ? "#dc2626" : "#94a3b8" });
    const title = svgEl("title");
    title.textContent = `已保存槽位 ${s.theta_g_deg.toFixed(2)}°` +
      (s.valid === false ? `（失效：工况 #${(s.causes || []).map((i) => i + 1).join(", #")}）`
        : s.valid === true ? "（有效）" : "");
    dot.appendChild(title);
    dot.style.cursor = "pointer";
    dot.addEventListener("click", (ev) => { ev.stopPropagation(); selectTheta(s.theta_g_deg); });
    slotG.appendChild(dot);
  });
  renderBarMarkers();
}

$("ringSvg").addEventListener("click", (ev) => {
  const svg = $("ringSvg");
  const rect = svg.getBoundingClientRect();
  const scale = 420 / rect.width;
  const x = (ev.clientX - rect.left) * scale;
  const y = (ev.clientY - rect.top) * scale;
  const ang = norm360((Math.atan2(x - 210, -(y - 210)) * 180) / Math.PI);
  selectTheta(ang);
});

// ---------------------------------------------------------------------------
// Slots panel
// ---------------------------------------------------------------------------
function renderSlots() {
  const list = $("slotList");
  list.innerHTML = "";
  $("slotCount").textContent = state.slots.length;
  if (!state.slots.length) {
    list.innerHTML = `<div class="empty-note">还没有保存槽位。选择 θg 后点击“保存当前 θg 到槽位”。</div>`;
    return;
  }
  const statusMap = new Map(state.slotStatus.map((s) => [s.id, s]));
  state.slots.forEach((s) => {
    const st = statusMap.get(s.id);
    const valid = st ? st.valid : null;
    const item = document.createElement("div");
    item.className = "slot-item " + (valid === true ? "valid" : valid === false ? "invalid" : "");
    const cause = st && !st.valid && st.cause_details?.length
      ? `由工况 ${st.cause_details.map((d) => `#${d.index + 1}(W=${d.W},U=${d.U})`).join("、")} 造成`
      : "";
    item.innerHTML = `
      <div class="slot-main">
        <div class="slot-theta">θg = ${Number(s.theta_g_deg).toFixed(2)}°</div>
        ${cause ? `<div class="slot-cause">${cause}</div>` : ""}
      </div>
      <span class="badge ${valid === true ? "valid" : valid === false ? "invalid" : "unknown"}">
        ${valid === true ? "有效" : valid === false ? "失效" : "待计算"}
      </span>
      <button class="slot-del" title="删除" type="button">✕</button>`;
    item.addEventListener("click", (ev) => {
      if (ev.target.classList.contains("slot-del")) return;
      selectTheta(s.theta_g_deg);
    });
    item.querySelector(".slot-del").addEventListener("click", async (ev) => {
      ev.stopPropagation();
      try {
        const r = await api(`/api/slots/${encodeURIComponent(s.id)}`, undefined, "DELETE");
        state.slots = r.state.slots || [];
        state.slotStatus = slotStatuses(state.slots, state.analysis);
        renderSlots(); renderRing();
      } catch (e) { alert("删除失败：" + e.message); }
    });
    list.appendChild(item);
  });
}

// ---------------------------------------------------------------------------
// Detail table + heatmap
// ---------------------------------------------------------------------------
function cavText(c) {
  if (!c.cavitation || !c.cavitation.length) return "无";
  return c.cavitation.slice(0, 4).map((r) => {
    const end = norm360(r.start_deg + r.length_deg);
    return `${r.start_deg.toFixed(1)}°→${end.toFixed(1)}°(z[${r.z_lo.toFixed(2)},${r.z_hi.toFixed(2)}])`;
  }).join("；");
}

function renderDetail() {
  const body = $("detailBody");
  body.innerHTML = "";
  $("detailTheta").textContent = `θg = ${state.theta.toFixed(2)}°`;
  const conds = state.inspect?.conditions || [];
  if (!conds.length) {
    body.innerHTML = `<tr><td colspan="9" class="muted center">暂无结果。</td></tr>`;
    return;
  }
  conds.forEach((c, i) => {
    const tr = document.createElement("tr");
    if (i === state.condIndex) tr.classList.add("active");
    const cap = c.eps_cap ?? 0.9;
    const ok = c.converged && c.epsilon <= cap + 1e-6;
    tr.innerHTML = `
      <td><strong>${i + 1}</strong></td>
      <td>${fmt(c.W, 3)}</td>
      <td>${fmt(c.U, 3)}</td>
      <td><strong>${fmt(c.epsilon, 5)}</strong></td>
      <td>${fmt(c.beta_deg, 2)}°</td>
      <td>${fmt(c.pmax, 4)}</td>
      <td>${(c.residual_rel ?? 0).toExponential(2)}</td>
      <td><span class="pill-state ${ok ? "ok" : "bad"}">${ok ? "满足" : "超限/未收敛"}</span>
          <div class="muted" style="font-size:11px">ε上限 ${fmt(cap, 3)}</div></td>
      <td class="cav-text">${cavText(c)}</td>`;
    tr.addEventListener("click", () => {
      if (state.condIndex === i && state.inspect) { renderHeatmap(); return; }
      state.condIndex = i;
      renderDetail();
      runInspect();
    });
    body.appendChild(tr);
  });
  renderHeatmap();
}

function renderHeatmap() {
  const canvas = $("heatCanvas");
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.fillStyle = "#0b1220";
  ctx.fillRect(0, 0, W, H);
  const f = state.inspect?.field;
  const c = state.inspect?.conditions?.[state.condIndex];
  $("heatTitle").textContent = c
    ? `压力场 p(θ,z) — 工况 #${state.condIndex + 1}（W=${fmt(c.W, 2)}, U=${fmt(c.U, 2)}），θg=${state.theta.toFixed(1)}°`
    : "压力场云图";
  if (!f || !f.p || !c) {
    ctx.fillStyle = "#64748b"; ctx.font = "16px sans-serif"; ctx.textAlign = "center";
    ctx.fillText("选择 θg 后绘制压力场", W / 2, H / 2);
    return;
  }
  const Nt = f.ntheta, Nz = f.nz;
  const pmax = Math.max(c.pmax || 1, ...f.p, 1e-9);
  $("cbMax").textContent = pmax.toFixed(3);
  const L = 54, R = 14, T = 12, B = 36;
  const pw = W - L - R, ph = H - T - B;
  const cw = pw / Nt, ch = ph / Nz;
  for (let k = 0; k < Nt; ++k) {
    for (let l = 0; l < Nz; ++l) {
      const p = f.p[k * Nz + l];
      const z = f.z[l];
      const yc = T + ph * (0.5 - z);
      ctx.fillStyle = colormap(p / pmax);
      ctx.fillRect(L + k * cw, yc - ch / 2, cw + 0.6, ch + 0.6);
    }
  }
  // Cavitation overlay.
  if (f.cav) {
    ctx.fillStyle = "rgba(2,6,23,0.55)";
    for (let k = 0; k < Nt; ++k) for (let l = 0; l < Nz; ++l) {
      if (f.cav[k * Nz + l]) {
        const z = f.z[l];
        const yc = T + ph * (0.5 - z);
        ctx.fillRect(L + k * cw, yc - ch / 2, cw + 0.6, ch + 0.6);
      }
    }
  }
  // Groove rectangle: theta_g +/- 0.1 rad, |z| <= 0.3 (split at wrap).
  const half = 0.1 * 180 / Math.PI;
  const gzTop = T + ph * (0.5 - 0.3), gzBot = T + ph * (0.5 + 0.3);
  ctx.strokeStyle = "#60a5fa"; ctx.lineWidth = 2;
  const rects = [];
  let g0 = state.theta - half, g1 = state.theta + half;
  if (g0 < 0) { rects.push([0, g1], [360 + g0, 360]); }
  else if (g1 > 360) { rects.push([g0, 360], [0, g1 - 360]); }
  else rects.push([g0, g1]);
  rects.forEach(([a, b]) => {
    ctx.strokeRect(L + (a / 360) * pw, gzTop, ((b - a) / 360) * pw, gzBot - gzTop);
  });
  // Axes.
  ctx.strokeStyle = "#94a3b8"; ctx.fillStyle = "#cbd5e1"; ctx.lineWidth = 1; ctx.font = "11px sans-serif";
  ctx.beginPath(); ctx.moveTo(L, T); ctx.lineTo(L, T + ph); ctx.lineTo(L + pw, T + ph); ctx.stroke();
  ctx.textAlign = "center";
  [0, 90, 180, 270, 360].forEach((a) => {
    const x = L + (a / 360) * pw;
    ctx.beginPath(); ctx.moveTo(x, T + ph); ctx.lineTo(x, T + ph + 4); ctx.stroke();
    ctx.fillText(`${a}°`, x, H - 12);
  });
  ctx.textAlign = "right";
  [-0.5, -0.25, 0, 0.25, 0.5].forEach((z) => {
    const y = T + ph * (0.5 - z);
    ctx.beginPath(); ctx.moveTo(L - 4, y); ctx.lineTo(L, y); ctx.stroke();
    ctx.fillText(z.toFixed(2), L - 7, y + 4);
  });
  ctx.save();
  ctx.translate(15, T + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = "center";
  ctx.fillText("z", 0, 0);
  ctx.restore();
}

// ---------------------------------------------------------------------------
// Flows
// ---------------------------------------------------------------------------
function setBusy(on, msg) {
  state.busy = on;
  $("analyzeBtn").disabled = on;
  $("inspectBtn").disabled = on;
  const m = $("analyzeMsg");
  if (msg !== undefined) { m.className = "msg" + (on ? "" : ""); m.textContent = msg; }
  if (on) { m.className = "msg"; m.textContent = msg || "求解中…"; }
}

async function runAnalyze() {
  let form;
  try { form = readConditionsFromForm(); } catch (e) {
    const m = $("analyzeMsg"); m.className = "msg error"; m.textContent = e.message; return;
  }
  state.conditions = form.conds;
  state.hMin = form.hMin;
  setBusy(true, "正在并行求解最多 6 个工况并扫描 θg（约数秒至数十秒）…");
  const t0 = performance.now();
  try {
    const data = await api("/api/analyze", { conditions: form.conds, h_min: form.hMin });
    state.analysis = data;
    state.slotStatus = data.slot_status || slotStatuses(state.slots, data);
    const secs = ((performance.now() - t0) / 1000).toFixed(1);
    $("runTiming").classList.remove("hidden");
    $("runTiming").textContent = `计算耗时 ${data.elapsed_ms ? (data.elapsed_ms / 1000).toFixed(1) : secs} s（页面 ${secs} s）`;
    $("analyzeMsg").className = "msg ok";
    const nSeg = (data.segments || []).length;
    $("analyzeMsg").textContent = `完成：得到 ${nSeg} 段可行 θg 集合；槽位状态已更新。`;
    renderSegments(); renderSlots(); renderRing();
    // Choose a theta to inspect: keep current if feasible, else first segment mid.
    const segs = data.segments || [];
    let target = state.theta;
    if (segs.length && !angleInArcs(target, segs)) {
      const pieces = linearPieces(segs[0]);
      target = norm360((pieces[0][0] + pieces[0][1]) / 2);
    }
    selectTheta(target, true);
  } catch (e) {
    $("analyzeMsg").className = "msg error";
    $("analyzeMsg").textContent = "计算失败：" + e.message;
  } finally {
    setBusy(false);
  }
}

function buildSeeds(theta) {
  const tracks = state.analysis?.conditions || [];
  return tracks.map((c) => {
    const tr = c.track || [];
    if (!tr.length) return { eps: NaN, beta_deg: NaN };
    let best = tr[0], bd = Infinity;
    for (const t of tr) {
      const d = Math.abs(((t.g_deg - theta + 540) % 360) - 180);
      if (d < bd) { bd = d; best = t; }
    }
    return { eps: best.eps, beta_deg: best.beta_deg };
  });
}

async function runInspect() {
  let form;
  try { form = readConditionsFromForm(); } catch (e) { return; }
  const theta = norm360(parseFloat($("thetaInput").value) || 0);
  state.theta = theta;
  $("thetaInput").value = theta.toFixed(1);
  const msg = $("inspectMsg");
  msg.className = "msg inline"; msg.textContent = "求解各工况…";
  try {
    const payload = {
      conditions: form.conds, h_min: form.hMin, theta_g_deg: theta,
      want_field: true, field_ntheta: 160, field_nz: 41, field_condition: state.condIndex,
    };
    if (state.analysis && state.analysis.conditions?.length === form.conds.length) {
      payload.seeds = buildSeeds(theta);
    }
    const data = await api("/api/inspect", payload);
    state.inspect = data;
    renderDetail(); renderRing();
    msg.textContent = `完成（${(data.elapsed_ms / 1000).toFixed(1)} s）`;
  } catch (e) {
    msg.className = "msg inline"; msg.style.color = "var(--red)";
    msg.textContent = "详情求解失败：" + e.message;
  }
}

function selectTheta(deg, autoInspect = false) {
  state.theta = norm360(deg);
  $("thetaInput").value = state.theta.toFixed(1);
  renderRing(); renderBarMarkers();
  if (autoInspect || state.analysis) runInspect();
}

// ---------------------------------------------------------------------------
// Slot actions + bootstrap
// ---------------------------------------------------------------------------
async function saveCurrentSlot() {
  const theta = norm360(parseFloat($("thetaInput").value) || state.theta);
  try {
    const r = await api("/api/slots", { theta_g_deg: theta });
    state.slots = r.state.slots || [];
    state.slotStatus = slotStatuses(state.slots, state.analysis);
    renderSlots(); renderRing();
    $("analyzeMsg").className = "msg ok";
    $("analyzeMsg").textContent = `已保存槽位 θg=${theta.toFixed(2)}°（重启后保留）。`;
  } catch (e) { alert("保存槽位失败：" + e.message); }
}

async function bootstrap() {
  renderRingTicks();
  renderCondRows();
  renderSlots();
  renderRing();
  try {
    const health = await api("/api/health", undefined, "GET");
    $("libVersion").textContent = `求解库 v${health.version} · C++`;
  } catch (_) {
    $("libVersion").textContent = "求解器未连接";
  }
  try {
    const r = await api("/api/state", undefined, "GET");
    const st = r.state || {};
    state.slots = st.slots || [];
    if (Array.isArray(st.conditions) && st.conditions.length) {
      state.conditions = st.conditions.map((c) => ({ W: c.W, U: c.U }));
      $("hMinInput").value = st.h_min ?? 0.1;
    }
    renderCondRows(); renderSlots(); renderRing();
  } catch (e) {
    console.warn("state load failed", e);
  }
  // Auto-run the selection on first load so the page is immediately useful.
  runAnalyze();
}

// Wire controls.
$("addCondBtn").addEventListener("click", () => {
  if (state.conditions.length >= MAX_COND) return;
  state.conditions.push({ W: 2.0, U: 1.0 });
  renderCondRows(); markDirty();
});
$("analyzeBtn").addEventListener("click", runAnalyze);
$("inspectBtn").addEventListener("click", runInspect);
$("saveSlotBtn").addEventListener("click", saveCurrentSlot);
$("thetaInput").addEventListener("change", () => selectTheta(parseFloat($("thetaInput").value) || 0));
$("thetaInput").addEventListener("keydown", (e) => { if (e.key === "Enter") runInspect(); });
$("angleBar").addEventListener("click", (ev) => {
  const bar = $("angleBar");
  const rect = bar.getBoundingClientRect();
  selectTheta(norm360(((ev.clientX - rect.left) / rect.width) * 360));
});
window.addEventListener("resize", () => { if (state.inspect) renderHeatmap(); });

bootstrap();
