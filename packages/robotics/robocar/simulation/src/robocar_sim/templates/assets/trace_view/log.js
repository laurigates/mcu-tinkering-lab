// ---- event log ----------------------------------------------------------------
const LOGGED = EV.filter((e) => e.t !== "head");
const summary = (e) => {
  const skip = new Set(["t", "at_ms"]);
  if (e.t === "wheels") return `L ${e.left.drive} ${e.left.duty} · R ${e.right.drive} ${e.right.duty}`;
  if (e.t === "cycle") return `why ${e.why} · ${e.cause ?? ""}${e.requested ? " · request" : ""} · step ${e.step ?? "-"}`;
  return Object.entries(e).filter(([k]) => !skip.has(k))
    .map(([k, v]) => `${k} ${typeof v === "object" ? JSON.stringify(v) : v}`).join(" · ");
};
const logEl = $("log");
const logRows = LOGGED.map((e) => {
  const d = document.createElement("div");
  d.innerHTML = `<b></b>`; d.querySelector("b").textContent = e.t;
  d.append(` ${fmt(e.at_ms)}  ${summary(e)}`);
  d.title = JSON.stringify(e);
  d.onclick = () => seek(e.at_ms);
  logEl.append(d); return d;
});
let lastNow = -1;
function updateLog() {
  const now = lastAt(LOGGED, t, "at_ms");
  if (now === lastNow) return;
  for (let i = 0; i < logRows.length; i++) {
    logRows[i].classList.toggle("past", i <= now);
    logRows[i].classList.toggle("now", i === now);
  }
  if (now >= 0) logRows[now].scrollIntoView({ block: "nearest" });
  lastNow = now;
}
