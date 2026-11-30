// ---- timeline lanes -----------------------------------------------------------
const lanes = $("lanes"), lctx = lanes.getContext("2d"), tip = $("tip");
let win = [0, DUR];
const LANE_X = 74;
const RANGE_CAP = (() => {
  let m = 50;
  for (const f of FR) if (f.range_cm) for (const v of [f.range_cm.front, f.range_cm.rear]) if (v != null) m = Math.max(m, v);
  return Math.min(m, 200);
})();
const DUTY_MAX = 4095;
const VMAX = Math.max(10, ...FR.map((f) => Math.abs(f.v || 0)));
const EVENT_KINDS = [
  ["goal", "--accent"], ["model_request", "--muted"], ["force_stop", "--bad"], ["utterance", "--ok"],
  ["note_offered", "--warn"], ["note", "--warn"], ["announce", "--muted"], ["backoff", "--warn"],
];
function laneLayout(h) {
  const top = 6, gap = 6, ev = 28;
  const usable = h - top - ev - gap * 4 - 16;
  return {
    wheels: [top, usable * 0.32],
    range: [top + usable * 0.32 + gap, usable * 0.36],
    floor: [top + usable * 0.68 + gap * 2, 12],
    speed: [top + usable * 0.68 + gap * 3 + 12, usable * 0.32 - 12],
    events: [h - ev - 16, ev],
  };
}
const tx = (ms, w) => LANE_X + (ms - win[0]) / (win[1] - win[0]) * (w - LANE_X - 8);
const xt = (px, w) => win[0] + (px - LANE_X) / (w - LANE_X - 8) * (win[1] - win[0]);
function drawLanes() {
  const dpr = devicePixelRatio || 1, w = lanes.clientWidth, h = lanes.clientHeight;
  if (lanes.width !== w * dpr || lanes.height !== h * dpr) { lanes.width = w * dpr; lanes.height = h * dpr; }
  const c = lctx; c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, w, h);
  const L = laneLayout(h), fg = css("--fg"), muted = css("--muted"), line = css("--line");
  c.font = "11px system-ui"; c.textBaseline = "middle";
  const label = (txt, [y, hh]) => { c.fillStyle = muted; c.fillText(txt, 8, y + hh / 2); };
  const frame = ([y, hh]) => { c.strokeStyle = line; c.strokeRect(LANE_X + 0.5, y + 0.5, w - LANE_X - 8, hh); };
  for (const k of ["wheels", "range", "speed", "events"]) frame(L[k]);
  label("wheels", L.wheels); label("range cm", L.range); label("floor", L.floor); label("speed", L.speed); label("events", L.events);
  c.save(); c.beginPath(); c.rect(LANE_X, 0, w - LANE_X - 8, h); c.clip();

  // wheels: signed duty, brake as a red band at zero
  const [wy, wh] = L.wheels, wmid = wy + wh / 2;
  c.strokeStyle = line; c.beginPath(); c.moveTo(LANE_X, wmid); c.lineTo(w, wmid); c.stroke();
  const wheelLine = (side, color, dy) => {
    c.strokeStyle = color; c.lineWidth = 1.5; c.beginPath();
    let prevY = wmid; c.moveTo(tx(0, w), wmid);
    for (const s of WHEELS) {
      const x = tx(s.t, w), y = wmid - signed(s[side]) / DUTY_MAX * (wh / 2 - 2) + dy;
      c.lineTo(x, prevY); c.lineTo(x, y); prevY = y;
    }
    c.lineTo(tx(DUR, w), prevY); c.stroke(); c.lineWidth = 1;
    for (let i = 0; i < WHEELS.length; i++) {
      if (WHEELS[i][side].drive !== "brake") continue;
      const x0 = tx(WHEELS[i].t, w), x1 = tx(i + 1 < WHEELS.length ? WHEELS[i + 1].t : DUR, w);
      c.fillStyle = css("--bad"); c.globalAlpha = 0.35; c.fillRect(x0, wmid - 4 + dy, x1 - x0, 8); c.globalAlpha = 1;
    }
  };
  wheelLine("l", css("--accent"), -1); wheelLine("r", css("--ok"), 1);
  c.fillStyle = css("--accent"); c.fillText("L", w - 40, wy + 8); c.fillStyle = css("--ok"); c.fillText("R", w - 28, wy + 8);

  // range: front and rear as steps, the reflex threshold dashed
  const [ry, rh] = L.range, ryv = (cm) => ry + rh - Math.min(cm, RANGE_CAP) / RANGE_CAP * (rh - 2);
  c.setLineDash([4, 3]); c.strokeStyle = css("--bad"); c.beginPath();
  c.moveTo(LANE_X, ryv(STOP_THRESHOLD_CM)); c.lineTo(w, ryv(STOP_THRESHOLD_CM)); c.stroke(); c.setLineDash([]);
  const rangeLine = (key, color) => {
    c.strokeStyle = color; c.lineWidth = 1.5; c.beginPath(); let started = false, py = 0;
    for (const f of FR) {
      const v = f.range_cm?.[key];
      const x = tx(f.at_ms, w);
      if (v == null) { if (started) { c.lineTo(x, py); } started = false; continue; }
      const y = ryv(v);
      if (!started) { c.moveTo(x, y); started = true; } else { c.lineTo(x, py); c.lineTo(x, y); }
      py = y;
    }
    if (started) c.lineTo(tx(DUR, w), py);
    c.stroke(); c.lineWidth = 1;
  };
  if (V.meta.physics) { rangeLine("front", css("--accent")); rangeLine("rear", css("--warn")); }
  c.fillStyle = muted; c.fillText(`${RANGE_CAP}`, LANE_X + 3, ry + 7);
  c.fillStyle = css("--bad"); c.fillText(`${STOP_THRESHOLD_CM}`, LANE_X + 3, ryv(STOP_THRESHOLD_CM) - 6);
  if (V.meta.physics) { c.fillStyle = css("--accent"); c.fillText("front", w - 74, ry + rh - 8); c.fillStyle = css("--warn"); c.fillText("rear", w - 40, ry + rh - 8); }

  // floor: two thin bars, green on floor, red over an edge, one rectangle per run
  const [fy] = L.floor;
  for (const [k, dy] of [["front", 0], ["rear", 7]]) {
    let i = 0;
    while (i < FR.length) {
      if (!FR[i].floor) { i++; continue; }
      const on = FR[i].floor[k]; let j = i + 1;
      while (j < FR.length && FR[j].floor && FR[j].floor[k] === on) j++;
      const x0 = tx(FR[i].at_ms, w), x1 = tx(j < FR.length ? FR[j].at_ms : DUR, w);
      c.fillStyle = on ? css("--ok") : css("--bad"); c.globalAlpha = on ? 0.45 : 0.9;
      c.fillRect(x0, fy + dy, Math.max(1, x1 - x0), 5);
      i = j;
    }
  }
  c.globalAlpha = 1;

  // speed
  const [sy, sh] = L.speed, smid = sy + sh / 2;
  c.strokeStyle = line; c.beginPath(); c.moveTo(LANE_X, smid); c.lineTo(w, smid); c.stroke();
  c.strokeStyle = fg; c.beginPath();
  FR.forEach((f, i) => { const x = tx(f.at_ms, w), y = smid - (f.v || 0) / VMAX * (sh / 2 - 2); i ? c.lineTo(x, y) : c.moveTo(x, y); });
  c.lineTo(tx(FR.at(-1).at_ms + 33, w), smid); c.lineTo(tx(DUR, w), smid);
  c.stroke();
  c.fillStyle = muted; c.fillText(`±${VMAX.toFixed(0)} cm/s`, LANE_X + 3, sy + 7);
  // collisions on the speed lane
  for (let i = 0; i < FR.length; i++) if (FR[i].collided) {
    const x0 = tx(FR[i].at_ms, w), x1 = tx(i + 1 < FR.length ? FR[i + 1].at_ms : DUR, w);
    c.fillStyle = css("--bad"); c.globalAlpha = 0.25; c.fillRect(x0, sy, Math.max(2, x1 - x0), sh); c.globalAlpha = 1;
  }

  // events: one tick per record, coloured by kind; cycles that requested are tall
  const [ey, eh] = L.events;
  for (const e of EV) {
    const kind = EVENT_KINDS.find(([k]) => k === e.t);
    let color = kind ? css(kind[1]) : null, hh = eh * 0.55;
    if (e.t === "cycle") { color = e.requested ? css("--accent") : line; hh = e.requested ? eh - 4 : eh * 0.35; }
    if (!color) continue;
    const x = Math.round(tx(e.at_ms, w)) + 0.5;
    c.strokeStyle = color; c.lineWidth = e.t === "force_stop" || e.t === "goal" ? 2 : 1;
    c.beginPath(); c.moveTo(x, ey + eh - 2); c.lineTo(x, ey + eh - 2 - hh); c.stroke(); c.lineWidth = 1;
  }

  // time axis
  c.restore();
  c.fillStyle = muted; c.textBaseline = "top";
  const span = win[1] - win[0], steps = [10, 33, 100, 250, 500, 1000, 2000, 5000, 10000, 30000, 60000, 300000, 600000, 1800000, 3600000];
  const step = steps.find((s) => span / s < (w - LANE_X) / 70) ?? 3600000;
  for (let m = Math.ceil(win[0] / step) * step; m <= win[1]; m += step) {
    const x = tx(m, w);
    c.fillText(fmt(m).replace(/\.?0+ s$/, " s"), x - 10, h - 14);
    c.strokeStyle = line; c.beginPath(); c.moveTo(x + 0.5, h - 16); c.lineTo(x + 0.5, h - 19); c.stroke();
  }
  // playhead
  const px = Math.round(tx(t, w)) + 0.5;
  if (px >= LANE_X) { c.strokeStyle = css("--bad"); c.beginPath(); c.moveTo(px, 0); c.lineTo(px, h - 16); c.stroke(); }
}
let dragging = false;
lanes.addEventListener("pointerdown", (e) => { dragging = true; lanes.setPointerCapture(e.pointerId); seek(xt(e.offsetX, lanes.clientWidth)); });
lanes.addEventListener("pointerup", () => { dragging = false; });
lanes.addEventListener("pointermove", (e) => {
  const w = lanes.clientWidth, ms = xt(e.offsetX, w);
  if (dragging) { seek(ms); }
  // tooltip: nearest event within 5 px on the events lane, else the time
  const L = laneLayout(lanes.clientHeight);
  let text = fmt(Math.max(0, ms));
  if (e.offsetY >= L.events[0]) {
    let best = null, bd = 6;
    for (const ev of EV) { const d = Math.abs(tx(ev.at_ms, w) - e.offsetX); if (d < bd) { bd = d; best = ev; } }
    if (best) text = `${best.t} @ ${fmt(best.at_ms)}\n${summary(best)}`;
  }
  tip.textContent = text; tip.style.display = e.offsetX >= LANE_X ? "block" : "none";
  tip.style.left = Math.min(e.offsetX + 12, w - 200) + "px"; tip.style.top = Math.max(0, e.offsetY - 30) + "px";
});
lanes.addEventListener("pointerleave", () => { tip.style.display = "none"; });
lanes.addEventListener("wheel", (e) => {
  e.preventDefault();
  const w = lanes.clientWidth, at = xt(e.offsetX, w), k = Math.exp(e.deltaY * 0.0015);
  const span = Math.min(DUR, Math.max(200, (win[1] - win[0]) * k));
  let a = at - (at - win[0]) * span / (win[1] - win[0]);
  a = Math.min(Math.max(0, a), DUR - span); win = [a, a + span]; drawLanes();
}, { passive: false });
lanes.addEventListener("dblclick", () => { win = [0, DUR]; drawLanes(); });
