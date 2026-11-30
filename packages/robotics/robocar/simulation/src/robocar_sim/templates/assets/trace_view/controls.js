// ---- header ----------------------------------------------------------------
document.getElementById("title").textContent = V.meta.id;
document.getElementById("meta").textContent =
  `${V.meta.stories.join(", ")} · seed ${V.meta.seed} · ${(DUR / 1000).toFixed(1)} s · ${EV.length} records`;
document.getElementById("kind").textContent = V.meta.physics ? "physics plant" : "scripted world";
if (!V.meta.physics) document.getElementById("scene-note").textContent =
  "Scripted scenario: the world does not move with the robot, so it stays at the origin.";

// ---- state & controls -------------------------------------------------------
let t = 0, playing = false, speed = 1, view = "orbit";
const $ = (id) => document.getElementById(id);
const fmt = (ms) => {
  const s = ms / 1000;
  if (DUR < 120000) return s.toFixed(3) + " s";
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  return `${h}:${String(m).padStart(2, "0")}:${(s % 60).toFixed(1).padStart(4, "0")}`;
};
function seek(ms) { t = Math.min(DUR, Math.max(0, ms)); render(); }
$("play").onclick = () => { if (t >= DUR) t = 0; playing = !playing; $("play").textContent = playing ? "Pause" : "Play"; };
$("speed").onchange = (e) => { speed = +e.target.value; };
$("scrub").oninput = (e) => seek(+e.target.value / 1000 * DUR);
let camOn = true;
for (const b of document.querySelectorAll("#views button[data-view]")) b.onclick = () => setView(b.dataset.view);
$("cam").onclick = () => { camOn = !camOn; $("cam").classList.toggle("on", camOn); render(); };
function setView(v) {
  view = v;
  for (const b of document.querySelectorAll("#views button[data-view]")) b.classList.toggle("on", b.dataset.view === v);
  scene3d?.setView(v); render();
}
addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
  if (e.key === " ") { e.preventDefault(); $("play").click(); }
  else if (e.key === "ArrowRight") seek(t + (e.shiftKey ? 1000 : 33));
  else if (e.key === "ArrowLeft") seek(t - (e.shiftKey ? 1000 : 33));
  else if (e.key === "Home") seek(0);
  else if (e.key === "End") seek(DUR);
  else if (e.key === "c" || e.key === "C") $("cam").click();
  else if (e.key === "1") setView("orbit"); else if (e.key === "2") setView("chase"); else if (e.key === "3") setView("top");
  else if (e.key === "[") $("prev")?.click(); else if (e.key === "]") $("next")?.click();
});
// Scenario selector, present when the page was written with others: go to
// another page in the same camera view. A disabled end button ignores click().
const goPage = (id) => { if (id) location.href = `${encodeURIComponent(id)}.html#view=${view}`; };
if ($("pages")) {
  $("page").onchange = (e) => goPage(e.target.value);
  for (const b of $("pages").querySelectorAll("button[data-page]")) b.onclick = () => goPage(b.dataset.page);
}
