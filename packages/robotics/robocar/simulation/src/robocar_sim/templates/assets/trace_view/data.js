const V = JSON.parse(document.getElementById("view").textContent);
const R = V.robot, FR = V.frames, EV = V.events, DUR = Math.max(V.duration_ms, 1);
// Firmware figures the page marks on the timeline (main/reactive_controller.h).
const STOP_THRESHOLD_CM = 15;
const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

// ---- data derived once ------------------------------------------------------
// Wheel rotation for the drawing: integrate each side's arc from the poses.
// A skid-steer side turns as if the track were skid_factor times as wide.
(function wheelAngles() {
  const r = R.wheels.diameter_cm / 2, half = R.wheels.skid_factor * R.wheels.track_cm / 2;
  let l = 0, rr = 0;
  FR[0].wl = 0; FR[0].wr = 0;
  for (let i = 1; i < FR.length; i++) {
    const a = FR[i - 1], b = FR[i];
    const h = a.heading_deg * Math.PI / 180;
    const ds = (b.x_cm - a.x_cm) * Math.cos(h) + (b.y_cm - a.y_cm) * Math.sin(h);
    let dh = (b.heading_deg - a.heading_deg); dh = ((dh + 540) % 360) - 180;
    const dth = dh * Math.PI / 180;
    l += (ds - dth * half) / r; rr += (ds + dth * half) / r;
    b.wl = l; b.wr = rr;
  }
})();
// Speed along the heading, cm/s, between consecutive frames.
for (let i = 1; i < FR.length; i++) {
  const a = FR[i - 1], b = FR[i], dt = (b.at_ms - a.at_ms) / 1000;
  const h = a.heading_deg * Math.PI / 180;
  b.v = dt > 0 && dt < 0.07
    ? ((b.x_cm - a.x_cm) * Math.cos(h) + (b.y_cm - a.y_cm) * Math.sin(h)) / dt : 0;
}
FR[0].v = 0;
// Step series from events.
const series = (type, pick) => EV.filter((e) => e.t === type).map((e) => ({ t: e.at_ms, ...pick(e) }));
const WHEELS = series("wheels", (e) => ({ l: e.left, r: e.right }));
const HEAD = series("head", (e) => ({ pan: e.pan_deg, tilt: e.tilt_deg, mode: e.mode, settled: e.settled }));
const GOALS = series("goal", (e) => ({ kind: e.kind }));
const lastAt = (arr, t, key = "t") => {
  let lo = 0, hi = arr.length - 1, best = -1;
  while (lo <= hi) { const m = (lo + hi) >> 1; if (arr[m][key] <= t) { best = m; lo = m + 1; } else hi = m - 1; }
  return best;
};
const signed = (w) => !w ? 0 : w.drive === "forward" ? w.duty : w.drive === "reverse" ? -w.duty : 0;
function poseAt(t) {
  const i = Math.max(0, lastAt(FR, t, "at_ms"));
  const a = FR[i], b = FR[i + 1];
  // Pose records are written on change, one per 33 ms tick while moving; a
  // longer gap means the robot stood still, so hold rather than interpolate.
  if (!b || b.at_ms - a.at_ms > 70) return { ...a, idx: i };
  const k = (t - a.at_ms) / (b.at_ms - a.at_ms);
  let dh = b.heading_deg - a.heading_deg; dh = ((dh + 540) % 360) - 180;
  return { ...a, idx: i, x_cm: a.x_cm + (b.x_cm - a.x_cm) * k, y_cm: a.y_cm + (b.y_cm - a.y_cm) * k,
           heading_deg: a.heading_deg + dh * k, wl: a.wl + (b.wl - a.wl) * k, wr: a.wr + (b.wr - a.wr) * k };
}
