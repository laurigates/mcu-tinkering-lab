// ---- readout ------------------------------------------------------------------
function readout(p) {
  const w = WHEELS[lastAt(WHEELS, t)];
  const h = HEAD[lastAt(HEAD, t)];
  const g = GOALS[lastAt(GOALS, t)];
  const wheel = (x) => !x ? "coast 0" :
    `<span class="${x.drive === "brake" ? "bad" : x.drive === "coast" ? "" : "ok"}">${x.drive}</span> ${x.duty}`;
  const rng = (v, warn) => v == null ? '<span class="warn">no echo</span>' :
    `<span class="${warn && v < STOP_THRESHOLD_CM ? "bad" : ""}">${v} cm</span>`;
  const fl = (v) => v == null ? "–" : v ? '<span class="ok">floor</span>' : '<span class="bad">edge</span>';
  const rows = [
    ["time", fmt(t)],
    ["pose", `x ${p.x_cm.toFixed(1)} y ${p.y_cm.toFixed(1)} cm`],
    ["heading", `${p.heading_deg.toFixed(1)}°`],
    ["speed", `${(p.v ?? 0).toFixed(1)} cm/s`],
    ["wheel L", wheel(w?.l)], ["wheel R", wheel(w?.r)],
    ["range F", p.range_cm ? rng(p.range_cm.front, true) : "scripted"],
    ["range R", p.range_cm ? rng(p.range_cm.rear, false) : "scripted"],
    ["floor F/R", p.floor ? `${fl(p.floor.front)} / ${fl(p.floor.rear)}` : "scripted"],
    ["contact", `${p.collided ? '<span class="bad">collided</span>' : "clear"}${p.off_floor ? ' · <span class="bad">off floor</span>' : ""}`],
    ["goal", g ? g.kind : "–"],
    ["head", h ? `pan ${h.pan}° tilt ${h.tilt}° ${h.mode}${h.settled ? "" : " (moving)"}` : "–"],
  ];
  $("readout").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
}
