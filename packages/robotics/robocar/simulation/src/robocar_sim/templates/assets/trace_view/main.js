// ---- main loop ---------------------------------------------------------------------
let drawScene = () => {};
function render() {
  const p = poseAt(t);
  drawScene(p);
  readout(p);
  updateLog();
  drawLanes();
  $("time").textContent = `${fmt(t)} / ${fmt(DUR)}`;
  $("scrub").value = Math.round(t / DUR * 1000);
}
let last = performance.now();
function loop(now) {
  const dt = now - last; last = now;
  if (playing) {
    t += dt * speed;
    if (t >= DUR) { t = DUR; playing = false; $("play").textContent = "Play"; }
  }
  scene3d?.tick?.();
  render();
  requestAnimationFrame(loop);
}
const host = $("scene");
try {
  scene3d = await build3d(host);
} catch (err) {
  console.warn("three.js unavailable, using the 2D top view:", err);
  document.getElementById("views").style.display = "none";
  document.getElementById("scene-note").textContent += " (3D unavailable offline: 2D top view)";
  scene3d = topView(host);
}
drawScene = (p) => scene3d.draw(p);
new ResizeObserver(() => render()).observe($("timeline"));
const q = new URLSearchParams(location.hash.slice(1));
if (q.has("t")) t = Math.min(DUR, Math.max(0, +q.get("t")));
if (q.has("view")) setView(q.get("view"));
window.__trace = { seek, setView, get t() { return t; } };
requestAnimationFrame(loop);
