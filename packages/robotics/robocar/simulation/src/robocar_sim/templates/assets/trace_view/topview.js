// ---- 2D top view (also the fallback when three.js cannot load) ---------------------
function topView(host) {
  const cv = document.createElement("canvas"); host.prepend(cv);
  const c = cv.getContext("2d");
  const pts = V.arena ? V.arena.floor : [[-60, -60], [60, -60], [60, 60], [-60, 60]];
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const box = [Math.min(...xs) - 15, Math.min(...ys) - 15, Math.max(...xs) + 15, Math.max(...ys) + 15];
  return { setView() {}, draw(p) {
    const dpr = devicePixelRatio || 1, w = host.clientWidth, h = host.clientHeight;
    if (cv.width !== w * dpr || cv.height !== h * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
    const s = Math.min(w / (box[2] - box[0]), h / (box[3] - box[1]));
    // x forward is right, y left is up
    const X = (x) => (x - box[0]) * s + (w - (box[2] - box[0]) * s) / 2;
    const Y = (y) => h - ((y - box[1]) * s + (h - (box[3] - box[1]) * s) / 2);
    c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, w, h);
    c.fillStyle = css("--panel"); c.beginPath(); pts.forEach(([x, y], i) => i ? c.lineTo(X(x), Y(y)) : c.moveTo(X(x), Y(y))); c.closePath(); c.fill();
    c.strokeStyle = css("--fg"); c.lineWidth = 3;
    for (const wl of V.arena?.walls ?? []) { c.beginPath(); c.moveTo(X(wl.from[0]), Y(wl.from[1])); c.lineTo(X(wl.to[0]), Y(wl.to[1])); c.stroke(); }
    c.lineWidth = 1;
    c.strokeStyle = css("--accent"); c.globalAlpha = 0.5; c.beginPath();
    FR.forEach((f, i) => i ? c.lineTo(X(f.x_cm), Y(f.y_cm)) : c.moveTo(X(f.x_cm), Y(f.y_cm))); c.stroke(); c.globalAlpha = 1;
    const hd = p.heading_deg * Math.PI / 180, ch = R.chassis;
    c.save(); c.translate(X(p.x_cm), Y(p.y_cm)); c.rotate(-hd);
    c.fillStyle = p.collided ? css("--bad") : css("--fg"); c.globalAlpha = 0.8;
    c.fillRect(-ch.rear_overhang_cm * s, -ch.width_cm / 2 * s, (ch.front_overhang_cm + ch.rear_overhang_cm) * s, ch.width_cm * s);
    c.globalAlpha = 1;
    for (const k of ["front", "rear"]) {
      const m = R.rangefinders[k], v = p.range_cm?.[k];
      const a = m.heading_deg * Math.PI / 180, len = (v ?? 30) * s;
      c.strokeStyle = v == null ? css("--muted") : k === "front" && v < STOP_THRESHOLD_CM ? css("--bad") : css("--accent");
      c.setLineDash(v == null ? [3, 3] : []); c.beginPath(); c.moveTo(m.x_cm * s, -m.y_cm * s);
      c.lineTo((m.x_cm + Math.cos(a) * len / s) * s, -(m.y_cm + Math.sin(a) * len / s) * s); c.stroke(); c.setLineDash([]);
    }
    for (const k of ["front", "rear"]) {
      const m = R.floor_sensors[k]; c.fillStyle = p.floor && !p.floor[k] ? css("--bad") : css("--ok");
      c.beginPath(); c.arc(m.x_cm * s, -m.y_cm * s, 3, 0, 7); c.fill();
    }
    c.restore();
  } };
}
