"use strict";
/* RAW mine rover console: live operation + offline mission review. No external libraries,
   so it works on the rover's own Wi-Fi with no internet. */

const $ = (s, el = document) => el.querySelector(s);
const esc = (t) => String(t ?? "").replace(/[&<>"']/g, (c) => `&#${c.charCodeAt(0)};`);
const icon = (n) => `<svg class="i" aria-hidden="true"><use href="#i-${n}"/></svg>`;
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const C = {};
let CONFIG = { live: false, limits: {} };

const GAS = [
  { key: "ch4_pct", name: "Methane", sensor: "MQ-4", unit: "%", dp: 2 },
  { key: "co_ppm", name: "Carbon monoxide", sensor: "MQ-7", unit: "ppm", dp: 0 },
  { key: "o2_pct", name: "Oxygen", sensor: "AO-03", unit: "%", dp: 1 },
  { key: "h2s_ppm", name: "Hydrogen sulfide", sensor: "MQ-136", unit: "ppm", dp: 1 },
];
const STATE_TEXT = {
  idle: ["Waiting", "Place the rover at the start point, then start exploring."],
  exploring: ["Exploring", "Driving to the nearest unmapped opening."],
  paused: ["Paused", "Motors hold. Resume or drive by hand."],
  returning_home: ["Returning home", "Driving back to the start point for recovery."],
  done: ["Exploration finished", "No unmapped openings left within reach."],
};

/* ------------------------------------------------------------------ map view */
class MapView {
  constructor(canvas) {
    this.c = canvas; this.ctx = canvas.getContext("2d");
    this.img = null; this.info = null; this.s = 4; this.ox = 0; this.oy = 0;
    this.layers = () => {}; this.onUserMove = () => {};
    new ResizeObserver(() => this.resize()).observe(canvas);
    let drag = null;
    canvas.addEventListener("pointerdown", (e) => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
    canvas.addEventListener("pointermove", (e) => {
      if (!drag) return;
      this.ox += e.clientX - drag[0]; this.oy += e.clientY - drag[1]; drag = [e.clientX, e.clientY];
      this.onUserMove(); this.draw();
    });
    canvas.addEventListener("pointerup", () => (drag = null));
    canvas.addEventListener("pointercancel", () => (drag = null));   // the browser took the swipe to scroll
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      const r = canvas.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
      const k = Math.exp(-e.deltaY * 0.0015);
      this.ox = mx - (mx - this.ox) * k; this.oy = my - (my - this.oy) * k; this.s *= k;
      this.onUserMove(); this.draw();
    }, { passive: false });
  }
  resize() {
    const r = this.c.getBoundingClientRect(), d = devicePixelRatio || 1;
    this.c.width = r.width * d; this.c.height = r.height * d; this.w = r.width; this.h = r.height;
    this.ctx.setTransform(d, 0, 0, d, 0, 0);
    if (this.img && !this.fitted) this.fit(); else this.draw();
  }
  setMap(img, info) { this.img = img; this.info = info; if (!this.fitted) this.fit(); this.draw(); }
  knownBounds() {  // bbox of mapped (not "not seen") pixels, so fit() zooms to the mine, not the empty grid
    const im = this.img, cv = document.createElement("canvas"); cv.width = im.width; cv.height = im.height;
    const g = cv.getContext("2d"); g.drawImage(im, 0, 0);
    const d = g.getImageData(0, 0, im.width, im.height).data;
    let x0 = im.width, y0 = im.height, x1 = -1, y1 = -1;
    for (let y = 0; y < im.height; y += 2) for (let x = 0; x < im.width; x += 2) {
      const i = (y * im.width + x) * 4;
      if (d[i] === 16 && d[i + 1] === 16 && d[i + 2] === 18) continue;
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
    }
    return x1 < 0 ? [0, 0, im.width, im.height] : [x0 - 20, y0 - 20, x1 - x0 + 40, y1 - y0 + 40];
  }
  fit() {
    if (!this.img || !this.w || !this.h) return;     // not laid out yet: resize() will fit it
    this.fitted = true;
    const [bx, by, bw, bh] = this.knownBounds();
    this.s = Math.min(this.w / bw, this.h / bh) * 0.92;
    this.ox = (this.w - bw * this.s) / 2 - bx * this.s; this.oy = (this.h - bh * this.s) / 2 - by * this.s; this.draw();
  }
  w2px(x, y) {  // world (map frame, metres) -> image pixel
    const i = this.info; return [(x - i.origin_x) / i.resolution, i.height - (y - i.origin_y) / i.resolution];
  }
  w2s(x, y) { const [u, v] = this.w2px(x, y); return [this.ox + u * this.s, this.oy + v * this.s]; }
  center(x, y) { const [u, v] = this.w2px(x, y); this.ox = this.w / 2 - u * this.s; this.oy = this.h / 2 - v * this.s; }
  draw() {
    const g = this.ctx; g.fillStyle = "#101012"; g.fillRect(0, 0, this.w, this.h);
    if (!this.img) {
      g.fillStyle = css("--dim"); g.font = "14px system-ui"; g.textAlign = "center";
      g.fillText(this.emptyText || "Waiting for the first map…", this.w / 2, this.h / 2); return;
    }
    g.imageSmoothingEnabled = false;
    g.drawImage(this.img, this.ox, this.oy, this.img.width * this.s, this.img.height * this.s);
    this.ruler(g);
    this.layers(g, this);
  }
  ruler(g) {  // a faint metre grid and a scale bar, so sizes can be read off the map
    const pxm = this.s / this.info.resolution, step = [1, 2, 5, 10, 20, 50, 100].find((m) => m * pxm >= 56) || 200, d = step * pxm;
    const [x0, y0] = this.w2s(0, 0);
    g.strokeStyle = "rgba(255,255,255,.055)"; g.lineWidth = 1; g.beginPath();
    for (let x = x0 - Math.floor(x0 / d) * d; x < this.w; x += d) { g.moveTo(Math.round(x) + .5, 0); g.lineTo(Math.round(x) + .5, this.h); }
    for (let y = y0 - Math.floor(y0 / d) * d; y < this.h; y += d) { g.moveTo(0, Math.round(y) + .5); g.lineTo(this.w, Math.round(y) + .5); }
    g.stroke();
    const right = this.w - 18, y = this.rulerTop ? 34 : this.w < 520 ? 78 : this.h - 22;
    g.strokeStyle = css("--fg"); g.lineWidth = 1.5; g.beginPath();
    g.moveTo(right - d, y - 5); g.lineTo(right - d, y); g.lineTo(right, y); g.lineTo(right, y - 5); g.stroke();
    g.fillStyle = css("--fg"); g.font = `12px ${css("--mono")}`; g.textAlign = "right"; g.fillText(`${step} m`, right - 5, y - 7);
  }
}

function drawPath(g, mv, pts, color, width = 2) {
  if (pts.length < 2) return;
  g.strokeStyle = color; g.lineWidth = width; g.lineJoin = "round"; g.beginPath();
  pts.forEach(([x, y], i) => { const [a, b] = mv.w2s(x, y); i ? g.lineTo(a, b) : g.moveTo(a, b); });
  g.stroke();
}
function drawRover(g, mv, pose) {
  const [x, y] = mv.w2s(pose[0], pose[1]), r = Math.max(9, 0.3 / mv.info.resolution * mv.s);
  g.save(); g.translate(x, y); g.rotate(-pose[2]);
  g.fillStyle = css("--accent"); g.strokeStyle = "#0a0a0b"; g.lineWidth = 2;
  g.beginPath(); g.moveTo(r * 1.3, 0); g.lineTo(-r * 0.8, r * 0.75); g.lineTo(-r * 0.45, 0); g.lineTo(-r * 0.8, -r * 0.75); g.closePath();
  g.fill(); g.stroke(); g.restore();
}
function sevColor(s) {
  return { severe: "#ff7b7b", moderate: "#f3d66b", minor: "#8fd6a5", unknown: "#8d8d97" }[s] || "#8d8d97";
}
function drawCracks(g, mv, dets) {
  for (const d of dets) for (const c of d.cracks || []) {
    if (!c.world_xy) continue;
    const [x, y] = mv.w2s(...c.world_xy);
    g.fillStyle = sevColor(c.metrics.severity); g.strokeStyle = "#0a0a0b"; g.lineWidth = 2;
    g.beginPath(); g.arc(x, y, 6, 0, 7); g.fill(); g.stroke();
  }
}
function gasLevel(key, v) {
  const lim = CONFIG.limits[key]; if (v == null || !lim) return "ok";
  const [warn, danger, dir] = lim;
  if (dir === "high") return v >= danger ? "danger" : v >= warn ? "warn" : "ok";
  return v <= danger ? "danger" : v <= warn ? "warn" : "ok";
}
/* Gas tile: value, trend, and where it sits between safe, warning and danger. Used live and for a finished mission. */
function gasScale(key) {
  const [warn, danger, dir] = CONFIG.limits[key], lo = dir === "high" ? 0 : danger - (warn - danger) * 2, hi = dir === "high" ? danger * 1.3 : warn + (warn - danger) * 3;
  const a = Math.min(warn, danger), b = Math.max(warn, danger), kinds = dir === "high" ? ["ok", "warn", "danger"] : ["danger", "warn", "ok"];
  return { lo, hi, bars: [a - lo, b - a, hi - b].map((w, i) => `<i class="${kinds[i]}" style="flex:${w}"></i>`).join(""),
    text: dir === "high" ? [`warning ${warn}`, `danger ${danger}`] : [`danger ${danger}`, `warning ${warn}`] };
}
function gasTile(gdef) {
  const t = document.createElement("div"), sc = gasScale(gdef.key);
  t.className = "gtile none";
  t.innerHTML = `<div class="gname">${gdef.name}<span>${gdef.sensor}</span></div><div class="gval"></div>
    <svg viewBox="0 0 100 26" preserveAspectRatio="none" aria-hidden="true"><polyline/></svg>
    <div class="scale">${sc.bars}<b hidden></b></div><div class="glim"><span>${sc.text[0]}</span><span>${sc.text[1]}</span></div>`;
  return t;
}
function paintGas(t, gdef, v, series, note = "") {
  const { lo, hi } = gasScale(gdef.key), mark = $(".scale b", t), n = series.length;
  t.className = "gtile " + (v == null ? "none" : gasLevel(gdef.key, v));
  $(".gval", t).innerHTML = `${fmt(v, gdef.dp)}<small>${gdef.unit}${note && v != null ? " " + note : ""}</small>`;
  mark.hidden = v == null;
  if (v != null) mark.style.left = `${Math.max(0, Math.min(1, (v - lo) / (hi - lo))) * 100}%`;
  if (n < 2) return;
  const min = Math.min(...series), span = Math.max(...series) - min;
  $("polyline", t).setAttribute("points", series.map((x, i) => `${((i / (n - 1)) * 100).toFixed(2)},${span ? (24 - ((x - min) / span) * 22).toFixed(2) : 13}`).join(" "));
}
const fmt = (v, dp) => (v == null || isNaN(v) ? "—" : Number(v).toFixed(dp));

/* ------------------------------------------------------------------ live */
const live = { mv: null, ws: null, follow: true, mapVersion: -1, state: null, estop: false, dets: [] };

function setupLive() {
  live.mv = new MapView($("#live-map")); live.mv.rulerTop = true;
  live.mv.onUserMove = () => setFollow(false);
  live.mv.layers = (g, mv) => {
    const s = live.state; if (!s) return;
    g.fillStyle = "rgba(255,255,255,.55)";
    for (const [x, y] of s.scan || []) { const [a, b] = mv.w2s(x, y); g.fillRect(a - 1, b - 1, 2, 2); }
    drawPath(g, mv, s.trail || [], css("--accent"));
    drawCracks(g, mv, s.detections || []);
    const goal = s.explore && s.explore.goal;
    if (goal) {
      const [a, b] = mv.w2s(goal[0], goal[1]); g.strokeStyle = css("--accent"); g.lineWidth = 2; g.setLineDash([4, 3]);
      g.beginPath(); g.arc(a, b, 10, 0, 7); g.stroke(); g.setLineDash([]);
    }
    const home = s.explore && s.explore.home;
    if (home) { const [a, b] = mv.w2s(home[0], home[1]); g.strokeStyle = css("--fg"); g.lineWidth = 2; g.strokeRect(a - 5, b - 5, 10, 10); }
    if (s.pose) drawRover(g, mv, s.pose);
  };
  $("#live-follow").onclick = () => setFollow(!live.follow);
  $("#live-fit").onclick = () => { setFollow(false); live.mv.fit(); };
  document.querySelectorAll("[data-cmd]").forEach((b) => (b.onclick = () => cmd(b.dataset.cmd)));
  $("#estop").onclick = () => { live.estop = !live.estop; cmd(live.estop ? "estop" : "estop_release"); paintEstop(); };
  addEventListener("keydown", (e) => {
    if (e.code === "Space" && !$("#view-live").hidden && e.target.tagName !== "INPUT") {
      e.preventDefault(); live.estop = true; cmd("estop"); paintEstop();
    }
  });
  setupPad();
  GAS.forEach((gdef) => { const t = gasTile(gdef); t.id = "g-" + gdef.key; $("#gas").append(t); });
  const cam = $("#cam");
  cam.onload = () => ($("#cam-none").hidden = true);
  cam.onerror = () => { $("#cam-none").hidden = false; setTimeout(() => (cam.src = "/api/live/camera.mjpg?" + Date.now()), 3000); };
  cam.src = "/api/live/camera.mjpg";
  if (!CONFIG.can_explore) { $("#explore-actions").hidden = true; $("#run-title").textContent = "Recording"; }
  connect();
}
function setFollow(on) { live.follow = on; $("#live-follow").setAttribute("aria-pressed", on); }
function paintEstop() { $("#estop").classList.toggle("engaged", live.estop); }
async function cmd(action, arg = "") {
  try { await fetch("/api/live/cmd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ action, arg }) }); }
  catch (e) { console.warn(e); }
}

function connect() {
  const ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws/live");
  live.ws = ws;
  ws.onopen = () => { $("#link").textContent = "Connected to rover"; $("#link").className = "link up"; };
  ws.onclose = () => { $("#link").textContent = "Connection lost, retrying"; $("#link").className = "link down"; setTimeout(connect, 1500); };
  ws.onmessage = (e) => onState(JSON.parse(e.data));
}

function onState(s) {
  live.state = s;
  if (s.map_info && s.map_version !== live.mapVersion) {
    live.mapVersion = s.map_version;
    const img = new Image();
    img.onload = () => live.mv.setMap(img, s.map_info);
    img.src = "/api/live/map.png?v=" + s.map_version;
  } else if (s.map_info && live.mv.img) live.mv.info = s.map_info;
  if (live.follow && s.pose && live.mv.info) live.mv.center(s.pose[0], s.pose[1]);
  live.mv.draw();

  const env = s.env || {}, hist = s.env_hist || [];
  const bad = { warn: [], danger: [] };
  for (const gdef of GAS) {
    const v = env[gdef.key];
    paintGas($("#g-" + gdef.key), gdef, v, hist.map((h) => h[gdef.key]).filter((x) => x != null));
    bad[gasLevel(gdef.key, v)]?.push(gdef);
  }
  const fault = (s.rover || s.robot || {}).sensor_fault;
  const worst = bad.danger.length ? "danger" : bad.warn.length || fault ? "warn" : "", some = GAS.some((x) => env[x.key] != null), air = $("#air");
  const airHtml = !some ? "No readings yet<small>Waiting for the ESP32.</small>"
    : fault && !bad.danger.length && !bad.warn.length ? "Check the gas sensors<small>The ESP32 reports a sensor fault, so do not trust these readings.</small>"
    : !worst ? "Within limits<small>Hobby sensors: a screening check, not a safety clearance.</small>"
    : `${worst === "danger" ? "Danger" : "Warning"}<small>${[...bad.danger, ...bad.warn].map((x) => `${x.name} ${fmt(env[x.key], x.dp)} ${x.unit}`).join(", ")}</small>`;
  if (air.dataset.html !== airHtml) { air.dataset.html = airHtml; air.className = "air " + worst; air.innerHTML = airHtml; }   // announce changes only

  const ex = s.explore || {}, st = STATE_TEXT[ex.state] || ["Not exploring", ""];
  const area = ex.map ? ` · ${ex.map.explored_m2} m² mapped` : "";
  const time = ex.elapsed_s ? ` · ${Math.round(ex.elapsed_s / 60)} min` : "";
  const r = s.rover || {}, m = s.mission || {}, bits = [], sys = s.system || {};
  if (CONFIG.can_explore) $("#explore-state").innerHTML = `${st[0]}<small>${st[1]}${area}${time}</small>`;
  else {
    $("#explore-state").innerHTML = m.active
      ? `${esc(m.name)}<small>Saving to the SD card.</small>`
      : `Not recording<small>Drive by hand with the pad. Nothing stops the rover before an obstacle.</small>`;
    const pi = [];
    if (m.problem) pi.push(`<b>Problem: ${esc(m.problem)}</b>`);
    if (m.active && !(s.camera_age < 3)) pi.push("<b>No camera picture: video is not being saved</b>");
    if (sys.cpu_temp_c >= 80) pi.push("<b>The Pi is too hot</b>");
    if (sys.undervoltage) pi.push("<b>Pi supply voltage is low</b>");
    if (sys.disk_free_gb < 3) pi.push("<b>The SD card is almost full</b>");
    if (r.note) pi.push(esc(r.note));
    $("#pi-health").innerHTML = pi.join(" · ");
    $("#rec-start").hidden = !!m.active;
  }
  paintStrip(s, ex, r, m, sys);
  if (r.esp32_alive === false) bits.push("<b>ESP32 not responding: no sensor readings, no driving</b>");
  if (r.low_battery) bits.push("<b>Battery low</b>");
  if (r.sensor_fault) bits.push("<b>Gas sensor fault</b>");
  if (r.simulate) bits.push("Simulation mode");
  if (r.motor_fault) bits.push("<b>Motor fault</b>");
  if (CONFIG.can_explore) bits.push(m.active ? `Recording mission (${m.detections} cracks logged)` : "Not recording");
  if (r.cmd_source) bits.push("Drive: " + r.cmd_source);
  $("#rover-health").innerHTML = bits.join(" · ");
  $("#rec-stop").hidden = !(m.active && !CONFIG.replay);
  if (r.estop !== undefined && r.estop !== live.estop) { live.estop = r.estop; paintEstop(); }

  const dets = s.detections || [];
  $("#det-count").textContent = dets.length ? `(${dets.length})` : "";
  const sig = dets.map((d) => d.t).join();
  if (sig !== live.detSig) {
    live.detSig = sig;
    $("#live-dets").innerHTML = dets.length ? "" : `<li style="display:block;color:var(--dim);cursor:default">None yet. Cracks appear here as the camera finds them.</li>`;
    dets.forEach((d, i) => {
      const c = mainCrack(d), li = document.createElement("li");
      li.innerHTML = `<img src="/api/live/detection/${i}.jpg?t=${d.t}" alt="">
        <div><span class="sev ${d.worst_severity}">${d.worst_severity}</span><br>${widthText(c)}<br>
        <span style="color:var(--dim)">${c && c.world_xy ? `at ${c.world_xy[0].toFixed(1)}, ${c.world_xy[1].toFixed(1)} m` : "position unknown"}</span></div>`;
      li.onclick = () => lightbox(`/api/live/detection/${i}.jpg?t=${d.t}`, describe(d));
      $("#live-dets").append(li);
    });
  }
}

const mmss = (t) => `${String(Math.floor(t / 60)).padStart(2, "0")}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
function paintStrip(s, ex, r, m, sys) {
  const cell = (label, value, cls = "") => `<div class="cell ${cls}">${label}<b>${value}</b></div>`, out = [];
  const state = CONFIG.replay ? ["play", "Replay"] : m.active ? ["rec", "Recording"] : ["", "Standby"];
  out.push(`<div class="cell ${state[0]}"><span class="led"></span><b class="txt">${state[1]}</b></div>`);
  if (CONFIG.can_explore) {
    out.push(cell("Time", mmss(ex.elapsed_s || 0)), cell("Mapped", ex.map ? `${ex.map.explored_m2} m²` : "—"), cell("Cracks", (s.detections || []).length));
  } else {
    out.push(cell("Recorded", mmss(m.elapsed_s || 0)), cell("Driven", `${m.distance_m ?? 0} m`));
    out.push(cell("Video lost", m.dropped || 0, "opt2" + (m.dropped ? " warn" : "")));
    out.push(cell("Camera", s.camera_age < 3 ? "Live" : "No picture", s.camera_age < 3 ? "" : "danger"));
    out.push(cell("ESP32", r.esp32_alive ? "Live" : "Silent", r.esp32_alive ? "" : "danger"));
    const t = sys.cpu_temp_c, free = sys.disk_free_gb;
    out.push(cell("Pi", t == null ? "—" : `${Math.round(t)} °C`, t >= 80 ? "danger" : t >= 70 ? "warn" : ""));
    out.push(cell("CPU", sys.cpu_pct == null ? "—" : `${Math.round(sys.cpu_pct)}%`, "opt2"));
    out.push(cell("Free", free == null ? "—" : `${free < 10 ? free.toFixed(1) : Math.round(free)} GB`, free < 3 ? "danger" : ""));
  }
  const html = out.join(""), el = $("#strip");
  if (el.dataset.html !== html) { el.dataset.html = html; el.innerHTML = html; }
}

function setupPad() {
  const pad = $("#pad"), knob = $("#knob");
  let held = false, v = 0, w = 0, timer = null;
  const send = () => live.ws && live.ws.readyState === 1 && live.ws.send(JSON.stringify({ type: "teleop", v, w }));
  const move = (e) => {
    const r = pad.getBoundingClientRect(), R = r.width / 2;
    let dx = e.clientX - r.left - R, dy = e.clientY - r.top - R; const d = Math.hypot(dx, dy);
    if (d > R - 20) { dx *= (R - 20) / d; dy *= (R - 20) / d; }
    knob.style.left = R + dx - 27 + "px"; knob.style.top = R + dy - 27 + "px";
    v = (-dy / (R - 20)) * 0.35; w = (-dx / (R - 20)) * 1.0;
  };
  const release = () => {
    held = false; v = w = 0; send(); clearInterval(timer);
    knob.style.left = knob.style.top = ""; pad.style.cursor = "";
  };
  pad.addEventListener("pointerdown", (e) => { held = true; pad.setPointerCapture(e.pointerId); move(e); timer = setInterval(send, 100); });
  pad.addEventListener("pointermove", (e) => held && move(e));
  pad.addEventListener("pointerup", release); pad.addEventListener("pointercancel", release);
  // keyboard: arrows while the pad has focus
  const keys = new Set();
  pad.addEventListener("keydown", (e) => {
    if (!e.key.startsWith("Arrow")) return; e.preventDefault(); keys.add(e.key);
    v = (keys.has("ArrowUp") - keys.has("ArrowDown")) * 0.25; w = (keys.has("ArrowLeft") - keys.has("ArrowRight")) * 0.8; send();
  });
  pad.addEventListener("keyup", (e) => { keys.delete(e.key); if (!keys.size) { v = w = 0; send(); } });
}

/* ------------------------------------------------------------------ shared crack text */
function mainCrack(d) { return (d.cracks || []).reduce((a, c) => (!a || c.metrics.area_px > a.metrics.area_px ? c : a), null); }
function widthText(c) {
  if (!c) return "";
  const m = c.metrics;
  return m.max_width_mm ? `${m.max_width_mm.toFixed(1)} mm wide, ${(m.length_mm / 1000).toFixed(2)} m long`
    : `${m.max_width_px.toFixed(0)} px wide (distance to wall unknown)`;
}
function describe(d) {
  const when = new Date(d.t * 1000).toLocaleString();
  return [`${(d.cracks || []).length} crack region(s), worst: ${d.worst_severity}`, ...(d.cracks || []).map((c, i) =>
    `#${i + 1} ${c.metrics.severity}: ${widthText(c)}, confidence ${(c.score * 100).toFixed(0)}%` +
    (c.range_m ? `, wall ${c.range_m.toFixed(2)} m away` : "")), `Model: ${d.model || "?"} · ${when}`].join("\n");
}
function lightbox(src, text) { const d = $("#lightbox"); d.querySelector("img").src = src; d.querySelector(".lb-meta").textContent = text; d.showModal(); }

/* ------------------------------------------------------------------ missions */
let missions = null, openId = null;
const missionName = (m) => (m.mapping ? m.name : m.site || m.name).replace(/\.(mp4|mov|mkv|webm|avi|m4v|3gp)$/i, "").replace(/_/g, " ");
const when = (t) => new Date(t * 1000).toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit" });
const plural = (n, w) => `${n} ${w}${n === 1 ? "" : "s"}`;

async function loadMissions() {
  const ol = $("#missions");
  if (!missions) ol.innerHTML = `<li class="skel"></li><li class="skel"></li><li class="skel"></li>`;
  try {
    const r = await fetch("/api/missions");
    if (!r.ok) throw new Error(r.status);
    missions = await r.json();
  } catch {
    ol.innerHTML = `<li class="note">The mission list could not be loaded. <button type="button">Try again</button></li>`;
    $("button", ol).onclick = route;
    return false;
  }
  ol.innerHTML = missions.length ? "" : `<li class="note">No missions yet.</li>`;
  for (const m of missions) {
    const li = document.createElement("li"), n = (m.summary || {}).cracks ?? (m.summary || {}).detections;
    li.innerHTML = `<a href="#m=${encodeURIComponent(m.id)}" data-id="${esc(m.id)}">${esc(missionName(m))}<span class="when">${when(m.started)} · ${m.mapping ? "3D map" : m.recording ? "recording" : "rover"} · ${n == null ? "not finished" : plural(n, "crack")}</span></a>`;
    ol.append(li);
  }
  markOpen();
  return true;
}

function markOpen() {
  for (const a of document.querySelectorAll("#missions a")) {
    if (a.dataset.id === openId) a.setAttribute("aria-current", "page"); else a.removeAttribute("aria-current");
  }
}

function emptyPane() {
  openId = null;
  $("#mdetail").innerHTML = `<div class="empty"><h1>No missions yet</h1>
    <p>${CONFIG.can_upload ? "Upload a video to make your first 3D map." : "Start a recording to make your first mission."}</p>
    <a class="btn go" href="#new">${icon("plus")}New mission</a>
    <p class="hint">Have runs on the rover's SD card? Copy them into <code>${esc(CONFIG.missions_root)}</code> and reload this page.</p></div>`;
}

/* ------------------------------------------------------------------ new mission */
const job = { state: "idle" };
const STEPS = ["uploading", "following the camera", "building the 3D map", "looking for cracks"];
const STEP_TEXT = ["Upload the video", "Follow the camera", "Build the 3D map", "Look for cracks"];

function showJob() {
  const busy = job.state === "uploading" || job.state === "running", pct = Math.round((job.progress || 0) * 100);
  const row = $("#job-row"), link = `#m=${encodeURIComponent(job.mission)}`;
  row.hidden = job.state === "idle";
  row.href = job.state === "done" ? link : "#job";
  $(".job-name", row).textContent = job.name || "";
  $(".job-note", row).textContent = job.lost ? "Reconnecting…" : busy ? `${STEP_TEXT[STEPS.indexOf(job.stage)] || "Working"} · ${pct}%`
    : { done: "Map ready. Open it", failed: "Failed. See why", cancelled: "Cancelled" }[job.state] || "";
  $("progress", row).hidden = !busy; $("progress", row).value = job.progress || 0;

  $("#job-title").textContent = (job.name || "") + ({ done: " is ready", failed: " failed", cancelled: " was cancelled" }[job.state] || "");
  $("#job-text").textContent = job.lost ? "Lost contact with the dashboard. Trying again…"
    : job.state === "uploading" ? "Keep this page open until the upload is done."
    : job.state === "running" ? "This usually takes longer than the video itself. You can look at other missions meanwhile."
    : job.state === "failed" ? job.error : "";
  const at = STEPS.indexOf(job.stage), n = job.cracks === false ? 3 : 4, ol = $("#job-steps"), bar = $("#job-bar");
  ol.hidden = bar.hidden = !busy;
  if (ol.children.length !== n) ol.innerHTML = STEP_TEXT.slice(0, n).map((t) => `<li><span class="dot">${icon("check")}</span><span>${t}</span></li>`).join("");
  [...ol.children].forEach((li, i) => { li.className = i < at ? "past" : i === at ? "now" : ""; });
  $("progress", bar).value = job.progress || 0; $("b", bar).textContent = `${pct}%`;
  $("#job-warn").innerHTML = (job.state === "done" ? job.warnings || [] : []).map((x) => `<li>${icon("warn")}${esc(x)}</li>`).join("");
  const act = $("#job-actions"), want = busy ? "busy" : job.state;
  if (act.dataset.for !== want) {                          // rebuild only on a change, to keep keyboard focus
    act.dataset.for = want;
    act.innerHTML = busy ? `<button type="button">Cancel</button>`
      : job.state === "done" ? `<a class="btn go" href="${link}">Open the mission</a><a class="btn" href="#new">Map another video</a>`
      : `<a class="btn go" href="#new">Change and try again</a>`;
    if (busy) $("button", act).onclick = () => { if (job.xhr) job.xhr.abort(); else fetch("/api/video/cancel", { method: "POST" }); };
  }
  $("#vid-form .go").disabled = busy;
  $("#vid-form .go").textContent = busy ? "Another video is being mapped" : "Make 3D map";
}

async function pollJob() {
  let j;
  try { j = await (await fetch("/api/video")).json(); }
  catch { job.lost = true; showJob(); return setTimeout(pollJob, 3000); }
  Object.assign(job, { lost: false }, j);
  showJob();
  if (j.state === "running" || j.state === "uploading") return setTimeout(pollJob, 1000);
  if (j.state === "done") {
    await loadMissions();
    if (location.hash === "#job") { location.replace(`#m=${encodeURIComponent(j.mission)}`); $("#job-row").hidden = true; }
  }
}

/* #new=<id>: the video is already here, recorded by the rover. */
let recId = null;
function showSource(id) {
  recId = id;
  const m = id && (missions || []).find((x) => x.id === id);
  $("#drop").hidden = $("#vid-file").disabled = !!id; $("#rec-src").hidden = !id;
  if (!id) return;
  $("#rec-src b").textContent = m ? missionName(m) : id;
  $("#vid-title").value = `${m ? missionName(m) : id} 3D`.slice(0, 80);
  const lens = $("#vid-lens"); lens.selectedIndex = 1; lens.onchange();
}

function setupNew() {
  const form = $("#vid-form"), file = $("#vid-file"), title = $("#vid-title"), value = $("#vid-value"), lens = $("#vid-lens"), hfov = $("#vid-hfov");
  const err = $("#vid-err"), prev = $("#vid-prev"), drop = $("#drop"), MAX = 2 * 1024 ** 3;
  const rover = CONFIG.live && !CONFIG.replay;             // a replay is a recording: there is no rover to start
  const pick = (src) => {
    form.hidden = $("#vid-tips").hidden = src !== "video"; $("#rover-form").hidden = src !== "rover";
    document.querySelectorAll("[data-src]").forEach((b) => b.setAttribute("aria-pressed", b.dataset.src === src));
  };
  $("#src-pick").hidden = !(rover && CONFIG.can_upload);
  document.querySelectorAll("[data-src]").forEach((b) => (b.onclick = () => pick(b.dataset.src)));
  pick(CONFIG.can_upload ? "video" : "rover");

  let named = false;                                        // stop suggesting a name once the user typed one
  title.oninput = () => { named = !!title.value; };
  const fail = (t) => { err.hidden = !t; err.textContent = t || ""; };
  file.onchange = () => {
    const f = file.files[0];
    $(".drop-empty").hidden = !!f; $(".drop-full").hidden = !f; fail("");
    if (prev.src) URL.revokeObjectURL(prev.src);
    if (!f) return;
    const mb = f.size / 1e6, size = mb >= 1000 ? `${(mb / 1000).toFixed(1)} GB` : `${Math.max(1, Math.round(mb))} MB`;
    $("#vid-fname").textContent = f.name; $("#vid-finfo").textContent = size;
    prev.hidden = false;
    prev.onloadedmetadata = () => {
      const s = Math.round(prev.duration);
      if (Number.isFinite(s)) { $("#vid-finfo").textContent = `${size} · ${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")} min`; prev.currentTime = Math.min(1, s / 2); }
    };
    prev.onerror = () => { prev.hidden = true; };           // the browser may not play it; OpenCV still can
    prev.src = URL.createObjectURL(f);
    if (!named) title.value = f.name.replace(/\.\w+$/, "").slice(0, 80);
    if (f.size > MAX) fail("This video is larger than 2 GB. Trim it or export it smaller.");
  };
  for (const ev of ["dragenter", "dragover"]) drop.addEventListener(ev, (e) => { e.preventDefault(); drop.classList.add("over"); });
  for (const ev of ["dragleave", "drop"]) drop.addEventListener(ev, (e) => { e.preventDefault(); drop.classList.remove("over"); });
  drop.addEventListener("drop", (e) => { if (e.dataTransfer.files.length) { file.files = e.dataTransfer.files; file.onchange(); } });
  const kind = () => form.elements.measure.value;
  form.querySelectorAll("[name=measure]").forEach((x) => (x.onchange = () => {
    const k = kind(); value.value = "";
    $("#vid-value-row").hidden = value.disabled = !k;
    $("#vid-value-label").textContent = k === "path_length" ? "Distance" : "Camera height";
    value.placeholder = k === "path_length" ? "25" : "1.3";
  }));
  lens.options[1].textContent = `Rover camera (${CONFIG.default_hfov}°)`; lens.options[1].value = CONFIG.default_hfov;
  lens.onchange = () => { $("#vid-hfov-row").hidden = hfov.disabled = !!lens.value; };

  form.onsubmit = (e) => {
    e.preventDefault();
    const f = recId ? null : file.files[0], rec = recId;
    if (f && f.size > MAX) return;                               // the reason is already on screen
    const cracks = $("#vid-cracks").checked, name = title.value.trim() || (f ? f.name : rec);
    const q = new URLSearchParams({ ...(f ? { name: f.name } : {}), title: name, hfov: lens.value || hfov.value, cracks });
    if (kind()) q.set(kind(), value.value);
    const xhr = new XMLHttpRequest();                       // fetch() cannot report upload progress
    for (const k of Object.keys(job)) delete job[k];
    Object.assign(job, { state: "uploading", stage: "uploading", name, progress: 0, cracks, xhr });
    const end = (o) => { job.xhr = null; Object.assign(job, o); showJob(); };
    xhr.upload.onprogress = (p) => { job.progress = p.loaded / p.total; showJob(); };
    xhr.onload = () => {
      if (xhr.status === 200) { job.xhr = null; return pollJob(); }
      let d = ""; try { d = JSON.parse(xhr.responseText).detail; } catch { /* not JSON */ }
      end({ state: "failed", error: typeof d === "string" && d ? `${d[0].toUpperCase()}${d.slice(1)}.` : "The dashboard refused the upload. Check the values and try again." });
    };
    xhr.onerror = () => end({ state: "failed", error: "Lost contact with the dashboard during the upload. Check that it is still running, then try again." });
    xhr.onabort = () => end({ state: "cancelled" });
    xhr.open("POST", rec ? `/api/missions/${encodeURIComponent(rec)}/map?${q}` : `/api/video?${q}`);
    xhr.setRequestHeader("X-Upload", "1");
    xhr.send(f);
    showJob(); location.hash = "#job";
  };
  addEventListener("beforeunload", (e) => { if (job.xhr) e.preventDefault(); });

  $("#rec-stop").onclick = () => { if (confirm("Stop recording this mission?")) cmd("mission_stop"); };
  $("#rover-form").onsubmit = async (e) => {
    e.preventDefault();
    const msg = $("#rover-msg"), go = $("#rover-form .go"), active = () => live.state?.mission?.active;
    const say = (t) => { msg.hidden = !t; msg.textContent = t; };
    if (active()) return say("The rover is already recording a mission.");
    say(""); go.disabled = true; go.textContent = "Starting…";
    await cmd("mission_start", $("#rover-title").value.trim());
    for (let i = 0; i < 24 && !active(); i++) await new Promise((r) => setTimeout(r, 250));
    go.disabled = false; go.textContent = "Start recording";
    if (active()) location.hash = "#live";
    else say("The rover did not confirm that it is recording. Check that the SD card is not full, then try again.");
  };
  if (CONFIG.can_upload) fetch("/api/video").then((r) => r.json()).then((j) => {
    if (j.state === "running") pollJob(); else if (location.hash === "#job" && job.state === "idle") location.replace("#missions");
  });
}

/* ------------------------------------------------------------------ one mission */
async function openMission(id) {
  openId = id; markOpen();
  const root = $("#mdetail");
  root.innerHTML = `<div class="skel skel-title"></div><div class="skel skel-body"></div>`;
  let data;
  try {
    const r = await fetch(`/api/missions/${encodeURIComponent(id)}`);
    if (!r.ok) throw new Error(r.status === 404 ? "This mission is not in the missions folder any more." : "This mission could not be read. Its files may be damaged or incomplete.");
    data = await r.json();
  } catch (e) {
    if (openId === id) root.innerHTML = `<div class="empty"><h1>Mission not available</h1><p>${esc(e instanceof TypeError ? "Lost contact with the dashboard. Check that it is still running." : e.message)}</p></div>`;
    return;
  }
  if (openId !== id) return;                                // another mission was picked meanwhile
  root.innerHTML = ""; root.append($("#tpl-mission").content.cloneNode(true));
  const meta = data.meta, s = meta.summary || {}, map = meta.mapping;
  $(".mtitle", root).textContent = missionName(meta);
  const mins = ((meta.ended || meta.started) - meta.started) / 60;
  $(".msub", root).textContent = [new Date(meta.started * 1000).toLocaleString([], { dateStyle: "medium", timeStyle: "short" }),
    map ? `${Math.round(map.mapped_to_s - map.mapped_from_s)} of ${Math.round(map.video_s)} s of video mapped` : mins < 1 ? "under 1 min" : `${mins.toFixed(0)} min`,
    map ? "" : meta.robot].filter(Boolean).join(" · ");
  $(".msub", root).title = id;
  const rec = meta.recording, files = data.files || [];
  const warns = rec ? [rec.problem && `${rec.problem[0].toUpperCase()}${rec.problem.slice(1)}.`,
    !meta.ended && live.state?.mission?.id !== id && "This recording was not closed properly (power cut?). Its last seconds may be missing.",
    !files.includes("video.mkv") && "No video was recorded.",
    rec.clock_synced === false && "The Pi did not know the right date when this started, so the dates may be wrong. Times within the recording still match."].filter(Boolean)
    : map?.warnings ?? (map && !map.scale_is_real ? ["No measurement was given, so all distances are a guess."] : []);
  if (meta.env_simulated) warns.unshift("Gas and temperature are simulated demo data. Nothing was measured on this mission.");
  $(".warns", root).innerHTML = warns.map((x) => `<li>${icon("warn")}${esc(x)}</li>`).join("");
  $(".report", root).href = `/api/missions/${id}/report`;
  const exploreLink = $(".explore3d-link", root);
  if (data.map_info) exploreLink.href = `/static/explore3d.html?m=${encodeURIComponent(id)}`;
  if (!data.map_info || rec) exploreLink.setAttribute("hidden", "");       // a recording has a route but no walls yet
  if (rec && files.includes("video.mkv") && CONFIG.can_upload) {
    $(".map-it", root).hidden = false; $(".map-it", root).href = `#new=${encodeURIComponent(id)}`;
  }
  const box = $(".rec-files", root);
  box.hidden = !files.length;
  for (const f of files) {
    const a = document.createElement("a"); a.href = `/api/missions/${encodeURIComponent(id)}/file/${f}`; a.download = `${id}_${f}`; a.textContent = f;
    box.append(a);
  }
  const peak = (k, f = Math.max) => { const v = data.env.map((e) => e[k]).filter((x) => typeof x === "number"); return v.length ? f(...v) : null; };
  const stats = rec ? [] : [[s.explored_m2 ?? "—", "m² mapped"]];
  if (s.distance_m) stats.push([s.distance_m, map ? "m travelled" : "m driven"]);
  stats.push([data.detections.length, "crack photos"]);
  if (data.max_cpu_temp_c != null) stats.push([fmt(data.max_cpu_temp_c, 0), "hottest Pi °C"]);
  $(".mstats", root).innerHTML = stats.map(([v, l]) => `<div class="stat"><b>${v}</b><span>${l}</span></div>`).join("")
    + (data.env.length ? "" : `<div class="stat none">No gas readings on this mission</div>`);

  const gasBox = $(".mgas", root);
  for (const gdef of GAS) {
    const all = data.env.map((e) => e[gdef.key]).filter((x) => typeof x === "number");
    if (!all.length) continue;
    const low = CONFIG.limits[gdef.key][2] === "low", t = gasTile(gdef), k = Math.ceil(all.length / 150), trend = [];
    for (let i = 0; i < all.length; i += k) trend.push((low ? Math.min : Math.max)(...all.slice(i, i + k)));    // keep the peaks
    paintGas(t, gdef, peak(gdef.key, low ? Math.min : Math.max), trend, low ? "lowest" : "peak");
    gasBox.append(t);
  }
  gasBox.hidden = !gasBox.children.length;

  // map
  const mv = new MapView($(".mmap", root));
  mv.emptyText = data.map_info ? "Loading map…" : rec ? "No route: the wheel encoders sent nothing" : "No map was saved on this mission";
  $(".mfit", root).onclick = () => mv.fit();
  $(".colour-by", root).closest("label").hidden = !data.env.length;
  let colourBy = "";
  mv.layers = (g, mv) => {
    const path = data.path.map((p) => [p.x, p.y]);
    if (!colourBy) drawPath(g, mv, path, css("--accent"));
    else {
      for (const e of data.env) {
        if (typeof e.x !== "number" || isNaN(e.x)) continue;
        if (typeof e[colourBy] !== "number" || isNaN(e[colourBy])) continue;
        const [a, b] = mv.w2s(e.x, e.y);
        g.fillStyle = { ok: css("--ok"), warn: css("--warn"), danger: css("--danger") }[gasLevel(colourBy, e[colourBy])];
        g.beginPath(); g.arc(a, b, 4, 0, 7); g.fill();
      }
    }
    drawCracks(g, mv, data.detections);
    if (path.length) { const [a, b] = mv.w2s(path[0][0], path[0][1]); g.strokeStyle = css("--fg"); g.lineWidth = 2; g.strokeRect(a - 5, b - 5, 10, 10); }
  };
  if (data.map_info) {
    const img = new Image(); img.onload = () => mv.setMap(img, data.map_info); img.src = `/api/missions/${id}/map.png`;
  }
  const leg = $(".gas-legend", root);
  $(".colour-by", root).onchange = (e) => {
    colourBy = e.target.value; mv.draw(); leg.hidden = !colourBy;
    if (colourBy) {
      const hasAny = data.env.some((row) => typeof row[colourBy] === "number" && !isNaN(row[colourBy]));
      const l = CONFIG.limits[colourBy];
      leg.innerHTML = !hasAny
        ? `<div>No <b>${colourBy}</b> samples recorded in this mission</div>`
        : l
          ? `<div class="ramp"></div><div>ok → warn ${l[0]} → danger ${l[1]}${l[2] === "low" ? " (lower = worse)" : ""}</div>`
          : `<div>${colourBy}</div>`;
    }
  };

  // gallery
  const gal = $(".gallery", root);
  $(".cracks .count", root).textContent = data.detections.length ? `(${data.detections.length})` : "";
  $(".crack-note", root).hidden = !(map && data.detections.length);
  if (!data.detections.length) gal.innerHTML = `<li style="cursor:default;padding:10px;color:var(--dim)">No cracks were logged on this run.</li>`;
  for (const d of data.detections) {
    const c = mainCrack(d), li = document.createElement("li"), src = `/api/missions/${id}/file/detections/${d.id}_overlay.jpg`;
    li.innerHTML = `<button type="button"><img src="${esc(src)}" alt="" loading="lazy"><span class="cap"><span class="sev ${d.worst_severity}">${d.worst_severity}</span> · ${widthText(c)}</span></button>`;
    li.firstChild.onclick = () => lightbox(src, describe(d));
    gal.append(li);
  }
  setupCompare(root, id, data);
}

function setupCompare(root, id, data) {
  const cv = $(".plan-canvas", root), g = cv.getContext("2d");
  const res = $(".plan-res", root), yaw = $(".plan-yaw", root), start = $(".plan-start", root);
  const picker = $(".plan-picker", root), nameInput = $(".plan-name", root);
  let planImg = null, planB64 = null, plans = data.plans || [];

  function renderSheetCards() {
    const sheets = $(".plan-sheets", root);
    const names = plans.map((p) => p.name);
    sheets.innerHTML = names.length ? "" : `<p class="hint">No plan sheets added for this mission yet.</p>`;
    for (const name of names) {
      const c = (data.comparisons || {})[name];
      const card = document.createElement("div");
      card.className = "plan-sheet-card";
      card.innerHTML = c
        ? `<b>${esc(name)}</b> · ${c.coverage_pct.toFixed(0)}% confirmed open · blocked ${c.blocked_m2.toFixed(1)} m² · overbreak ${c.overbreak_m2.toFixed(1)} m²`
        : `<b>${esc(name)}</b> · not compared yet`;
      card.onclick = () => { picker.value = name; picker.onchange(); };
      sheets.append(card);
    }
    picker.innerHTML = `<option value="">+ new sheet</option>` + names.map((n) => `<option value="${esc(n)}">${esc(n)}</option>`).join("");
  }
  renderSheetCards();
  $(".compare", root).open = plans.length > 0;

  picker.onchange = () => {
    const name = picker.value;
    nameInput.value = name;
    nameInput.disabled = !!name;        // renaming a stored sheet isn't supported; pick "+ new sheet" instead
    const p = plans.find((pp) => pp.name === name);
    if (p) {
      res.value = p.resolution; yaw.value = p.start_yaw_deg || 0;
      start.value = (p.start_px || []).join(", ");
      planB64 = null;
      if (p.image) loadPlan(`/api/missions/${id}/file/${p.image}?${Date.now()}`);
    } else {
      planImg = null; planB64 = null; res.value = 0.05; yaw.value = 0; start.value = "";
      g.clearRect(0, 0, cv.width, cv.height);
    }
    const c = name && (data.comparisons || {})[name];
    $(".cmp-result", root).innerHTML = "";
    if (c) showCompare(root, id, c);
  };

  function loadPlan(src) { const im = new Image(); im.onload = () => { planImg = im; cv.width = im.width; cv.height = im.height; paint(); }; im.src = src; }
  function paint() {
    if (!planImg) return;
    g.drawImage(planImg, 0, 0);
    const p = start.value.split(",").map(Number);
    if (p.length === 2 && p.every((x) => !isNaN(x))) {
      const a = (-Number(yaw.value) * Math.PI) / 180, L = Math.max(14, planImg.width / 30);
      g.strokeStyle = css("--accent"); g.fillStyle = css("--accent"); g.lineWidth = Math.max(2, planImg.width / 300);
      g.beginPath(); g.arc(p[0], p[1], L / 3, 0, 7); g.fill();
      g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(p[0] + L * Math.cos(a), p[1] + L * Math.sin(a)); g.stroke();
    }
  }
  $(".plan-file", root).onchange = (e) => {
    const f = e.target.files[0]; if (!f) return;
    const rd = new FileReader(); rd.onload = () => { planB64 = rd.result; loadPlan(rd.result); }; rd.readAsDataURL(f);
  };
  cv.onclick = (e) => {
    const r = cv.getBoundingClientRect();
    start.value = `${Math.round(((e.clientX - r.left) / r.width) * cv.width)}, ${Math.round(((e.clientY - r.top) / r.height) * cv.height)}`;
    paint();
  };
  yaw.oninput = paint; start.oninput = paint;
  $(".run-compare", root).onclick = async () => {
    const out = $(".cmp-result", root);
    const sp = start.value.split(",").map(Number);
    const name = (picker.value || nameInput.value || "").trim();
    if (!name) { out.innerHTML = `<p class="err">Name this plan sheet first (e.g. "North Section").</p>`; return; }
    if (!planImg) { out.innerHTML = `<p class="err">Upload the pre-blast plan image first.</p>`; return; }
    if (sp.length !== 2 || sp.some(isNaN)) { out.innerHTML = `<p class="err">Click the plan where the rover was placed.</p>`; return; }
    out.textContent = "Comparing…";
    const body = { name, resolution: Number(res.value), start_px: sp, start_yaw_deg: Number(yaw.value) };
    if (planB64) body.image_b64 = planB64;
    const r = await fetch(`/api/missions/${id}/compare`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json();
    if (!r.ok) { out.innerHTML = `<p class="err">${j.detail || "Comparison failed."}</p>`; return; }
    data.comparisons = { ...(data.comparisons || {}), [name]: j };
    if (!plans.some((p) => p.name === name)) plans.push({ name, resolution: Number(res.value), start_yaw_deg: Number(yaw.value), start_px: sp });
    renderSheetCards();
    picker.value = name;
    showCompare(root, id, j);
  };
  if (plans.length) { picker.value = plans[0].name; picker.onchange(); }
}

function showCompare(root, id, c) {
  const sheetPath = c.name && c.name !== "default" ? `plans/${encodeURIComponent(c.name)}/comparison.png` : "comparison.png";
  const ecc = c.ecc_correction || {};
  const note = ecc.status === "applied" ? `Alignment refined by ${ecc.shift_px.toFixed(1)} px, ${ecc.rot_deg.toFixed(1)}°.`
    : ecc.status ? `Alignment: ${ecc.status}.` : "";
  const rows = c.regions.map((r, i) => `<tr><td>${i + 1}</td><td class="kind-${r.kind}">${r.kind === "blocked" ? "Blocked / collapsed" : "Rock missing"}</td>
    <td>${r.area_m2.toFixed(1)} m²</td><td>${r.centroid_m[0].toFixed(1)} m E, ${r.centroid_m[1].toFixed(1)} m N</td></tr>`).join("");
  $(".cmp-result", root).innerHTML = `
    <img src="/api/missions/${id}/file/${sheetPath}?${Date.now()}" alt="Plan overlaid with the post-blast map">
    <div class="map-legend" style="position:static;background:none;padding:0">
      <span><i class="sw" style="background:#5ac85a"></i>As planned</span><span><i class="sw" style="background:#e62828"></i>Blocked</span>
      <span><i class="sw" style="background:#a0a0a0"></i>Not reached</span><span><i class="sw" style="background:#1e96e6"></i>Rock missing</span></div>
    <p>${c.coverage_pct.toFixed(0)}% of the planned roadway confirmed open. Blocked ${c.blocked_m2.toFixed(1)} m², not reached ${c.not_reached_m2.toFixed(1)} m². ${note}</p>
    ${rows ? `<table><tr><th>#</th><th>Change</th><th>Area</th><th>From start</th></tr>${rows}</table>` : "<p>No changes larger than 0.25 m² found.</p>"}`;
}

/* ------------------------------------------------------------------ boot */
/* The address decides what is shown (#live, #missions, #m=<id>, #new, #new=<id>, #job), so Back, reload and links work. */
const narrow = matchMedia("(max-width: 900px)");
let shown = null;
async function route() {
  const h = location.hash || (CONFIG.live ? "#live" : "#missions"), v = h === "#live" && CONFIG.live ? "live" : "missions";
  for (const b of document.querySelectorAll(".modes button")) b.setAttribute("aria-selected", b.dataset.view === v);
  $("#view-live").hidden = v !== "live"; $("#view-missions").hidden = v !== "missions";
  if (v === "live") { shown = h; live.mv.resize(); return; }
  const pane = h === "#job" ? "job" : h.split("=")[0] === "#new" ? "new" : "mission";
  const id = h.startsWith("#m=") ? decodeURIComponent(h.slice(3)) : null;
  $("#pane-new").hidden = pane !== "new"; $("#pane-job").hidden = pane !== "job"; $("#mdetail").hidden = pane !== "mission";
  $("#view-missions").classList.toggle("list", pane === "mission" && !id);      // phones show the list OR one page
  if (shown !== h) $(".mdetail").scrollTop = $("#view-missions").scrollTop = 0;
  shown = h;
  if (pane !== "mission") openId = null;
  if (!(await loadMissions()) || shown !== h) return;       // failed, or the user already moved on
  if (pane === "new") showSource(h.startsWith("#new=") ? decodeURIComponent(h.slice(5)) : null);
  if (pane !== "mission") return;
  if (id) { if (openId !== id) openMission(id); return; }
  if (!missions.length) emptyPane();
  else if (!narrow.matches) location.replace(`#m=${encodeURIComponent(missions[0].id)}`);
}
(async function boot() {
  try { CONFIG = await (await fetch("/api/config")).json(); }
  catch { $("#mdetail").innerHTML = ""; $("#view-live").innerHTML = `<p class="empty" style="padding:24px">The dashboard is not answering. Check that it is running, then reload this page.</p>`; return; }
  document.querySelectorAll(".modes button").forEach((b) => (b.onclick = () => (location.hash = b.dataset.view)));
  if (CONFIG.live) setupLive(); else $(".modes").hidden = true;
  setupNew();
  if (CONFIG.replay) $("#link").title = "Replaying a recorded mission";
  const box = $("#lightbox");
  box.onclick = (e) => { if (e.target === box) box.close(); };
  addEventListener("hashchange", route);
  narrow.addEventListener("change", route);
  route();
})();
