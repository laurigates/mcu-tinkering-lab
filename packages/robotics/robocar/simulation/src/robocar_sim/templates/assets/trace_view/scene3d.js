// ---- 3D scene --------------------------------------------------------------------
let scene3d = null;
async function build3d(host) {
  const THREE = await import("three");
  const { OrbitControls } = await import("three/addons/controls/OrbitControls.js");
  const dark = matchMedia("(prefers-color-scheme: dark)").matches;
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(devicePixelRatio || 1);
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  host.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(css("--scene-bg"));
  THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
  const camera = new THREE.PerspectiveCamera(40, 1, 1, 5000);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true; controls.dampingFactor = 0.12;
  scene.add(new THREE.HemisphereLight(0xffffff, dark ? 0x1a2028 : 0x9aa4b0, dark ? 1.4 : 1.8));
  const sun = new THREE.DirectionalLight(0xffffff, dark ? 1.6 : 2.0);
  sun.position.set(-120, -160, 260); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -250, right: 250, top: 250, bottom: -250, near: 10, far: 900 });
  scene.add(sun); scene.add(sun.target);

  const mat = (color, o = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.6, metalness: 0.05, ...o });
  const box = (sx, sy, sz, m, x = 0, y = 0, z = 0) => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), m); b.position.set(x, y, z);
    b.castShadow = true; b.receiveShadow = true; return b;
  };
  const cylZ = (r, len, m, seg = 24) => { const g = new THREE.CylinderGeometry(r, r, len, seg); g.rotateX(Math.PI / 2); const c = new THREE.Mesh(g, m); c.castShadow = true; return c; };

  // ---- arena
  // A physics scenario's surfaces are the plant's own texels (trace_view.surface_textures),
  // so the floor, the walls and the camera inset show what the planner's frames show.
  const SURF = V.surfaces;
  const texture = (t) => {
    const raw = atob(t.rgb), n = t.w * t.h, data = new Uint8Array(n * 4);
    for (let i = 0; i < n; i++) {
      data[4 * i] = raw.charCodeAt(3 * i); data[4 * i + 1] = raw.charCodeAt(3 * i + 1);
      data[4 * i + 2] = raw.charCodeAt(3 * i + 2); data[4 * i + 3] = 255;
    }
    const tx = new THREE.DataTexture(data, t.w, t.h, THREE.RGBAFormat);
    tx.colorSpace = THREE.SRGBColorSpace;
    tx.magFilter = THREE.NearestFilter; tx.minFilter = THREE.LinearMipmapLinearFilter;
    tx.generateMipmaps = true; tx.anisotropy = renderer.capabilities.getMaxAnisotropy();
    tx.needsUpdate = true; return tx;
  };
  const srgb = (c) => new THREE.Color().setRGB(c[0] / 255, c[1] / 255, c[2] / 255, THREE.SRGBColorSpace);
  const pts = V.arena ? V.arena.floor : [[-60, -60], [60, -60], [60, 60], [-60, 60]];
  const shape = new THREE.Shape(pts.map(([x, y]) => new THREE.Vector2(x, y)));
  const TABLE_T = 3;
  let floorMat;
  if (SURF) {
    // ExtrudeGeometry's top face takes its UVs from the shape's x, y in cm.
    const f = SURF.floor, map = texture(f);
    map.repeat.set(1 / (f.w * f.cm), 1 / (f.h * f.cm));
    map.offset.set(-f.x0 * map.repeat.x, -f.y0 * map.repeat.y);
    floorMat = mat(0xffffff, { roughness: 0.9, map });
  } else {
    floorMat = mat(dark ? 0x3a4350 : 0xd9cdb8, { roughness: 0.9 });
  }
  const floorMesh = new THREE.Mesh(new THREE.ExtrudeGeometry(shape, { depth: TABLE_T, bevelEnabled: false }), floorMat);
  floorMesh.position.z = -TABLE_T; floorMesh.receiveShadow = true; scene.add(floorMesh);
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2;
  const extent = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys));
  // The ground well below: a floor polygon with an open edge reads as a table top.
  if (SURF?.ground) {
    // The plant's ground: its texels around the floor, its base colour beyond, just
    // under the floor slab's top where it runs on at the floor's level.
    const G = SURF.ground, gz = -G.depth_cm - (G.depth_cm === 0 ? 0.05 : 0);
    const far = new THREE.Mesh(new THREE.PlaneGeometry(10000, 10000), mat(srgb(G.base), { roughness: 0.9 }));
    far.position.set(cx, cy, gz - 0.05); far.receiveShadow = true; scene.add(far);
    const map = texture(G);
    const near = new THREE.Mesh(new THREE.PlaneGeometry(G.w * G.cm, G.h * G.cm), mat(0xffffff, { roughness: 0.9, map }));
    near.position.set(G.x0 + G.w * G.cm / 2, G.y0 + G.h * G.cm / 2, gz); near.receiveShadow = true; scene.add(near);
  } else {
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(extent * 6, extent * 6), mat(dark ? 0x161b21 : 0xc9d0d8, { roughness: 1 }));
    ground.position.set(cx, cy, -70); ground.receiveShadow = true; scene.add(ground);
    const grid = new THREE.GridHelper(extent * 6, Math.round(extent * 6 / 10), dark ? 0x2b333d : 0xb4bcc6, dark ? 0x20262e : 0xbfc6cf);
    grid.rotation.x = Math.PI / 2; grid.position.set(cx, cy, -69.9); scene.add(grid);
  }
  if (!SURF) {
    const floorGrid = new THREE.GridHelper(extent, Math.round(extent / 10), dark ? 0x56606c : 0xb8ab94, dark ? 0x46505c : 0xc9bda7);
    floorGrid.rotation.x = Math.PI / 2; floorGrid.position.set(cx, cy, 0.05);
    floorGrid.material.transparent = true; floorGrid.material.opacity = 0.5;
    // Clip the grid to the floor polygon's bounding box only; good enough for rectangles.
    scene.add(floorGrid);
  }
  // Walls as the plant has them: no thickness, SURF.wall_height_cm tall, the texture
  // anchored at the wall's from end and the floor line, the same from either side.
  const wallH = SURF ? SURF.wall_height_cm : 30;
  (V.arena?.walls ?? []).forEach((wl, i) => {
    const dx = wl.to[0] - wl.from[0], dy = wl.to[1] - wl.from[1], len = Math.hypot(dx, dy);
    const m = SURF ? mat(0xffffff, { roughness: 0.85, map: texture(SURF.walls[i]), side: THREE.DoubleSide })
      : mat(dark ? 0x8a94a3 : 0xf2f2f0, { roughness: 0.8, side: THREE.DoubleSide });
    const g = new THREE.PlaneGeometry(len, wallH); g.rotateX(Math.PI / 2);
    const w = new THREE.Mesh(g, m);
    w.position.set((wl.from[0] + wl.to[0]) / 2, (wl.from[1] + wl.to[1]) / 2, wallH / 2);
    w.rotation.z = Math.atan2(dy, dx); w.castShadow = true; w.receiveShadow = true; scene.add(w);
  });
  // The ceiling: the plant's level plane, facing down only, so the orbit, chase and
  // top views look through it from above and the head camera sees it from below.
  if (SURF?.ceiling) {
    const g = new THREE.PlaneGeometry(10000, 10000); g.rotateX(Math.PI);
    const c = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: srgb(SURF.ceiling.rgb) }));
    c.position.set(cx, cy, SURF.ceiling.height_cm); scene.add(c);
  }
  const obsH = SURF ? SURF.obstacle_height_cm : 20;
  (V.arena?.obstacles ?? []).forEach((o, i) => {
    const m = mat(SURF ? srgb(SURF.obstacles[i]) : 0xb45309);
    if (o.box) { const b = box(o.box.size[0], o.box.size[1], obsH, m, o.box.center[0], o.box.center[1], obsH / 2); b.rotation.z = (o.box.heading_deg ?? 0) * Math.PI / 180; scene.add(b); }
    if (o.cylinder) { const g = new THREE.CylinderGeometry(o.cylinder.radius_cm, o.cylinder.radius_cm, obsH, 32); g.rotateX(Math.PI / 2); const c = new THREE.Mesh(g, m); c.position.set(o.cylinder.center[0], o.cylinder.center[1], obsH / 2); c.castShadow = true; scene.add(c); }
  });
  // path: the whole run faint, the part driven so far bright
  const pathPts = FR.map((f) => new THREE.Vector3(f.x_cm, f.y_cm, 0.3));
  const pathGeo = new THREE.BufferGeometry().setFromPoints(pathPts.length > 1 ? pathPts : [pathPts[0], pathPts[0]]);
  scene.add(new THREE.Line(pathGeo, new THREE.LineBasicMaterial({ color: css("--accent"), transparent: true, opacity: 0.25 })));
  const doneGeo = pathGeo.clone();
  scene.add(new THREE.Line(doneGeo, new THREE.LineBasicMaterial({ color: css("--accent") })));

  // ---- robot (x forward, y left, z up; origin at the centre of the wheels on the floor)
  const ch = R.chassis, wh = R.wheels, rad = wh.diameter_cm / 2;
  const wheelW = Math.max(1.5, Math.min(3, ch.width_cm - wh.track_cm));
  const plateW = wh.track_cm - wheelW - 0.6, plateL = ch.front_overhang_cm + ch.rear_overhang_cm;
  const plateZ = rad + 0.4;
  const robot = new THREE.Group(); scene.add(robot);
  // Chassis plate (the 4WD kit's acrylic), the parts the plant models outline it.
  const plate = box(plateL, plateW, 0.3, mat(0xc7e3ff, { transparent: true, opacity: 0.55, roughness: 0.2 }),
    (ch.front_overhang_cm - ch.rear_overhang_cm) / 2, 0, plateZ);
  robot.add(plate);
  // Four TT gear motors under the plate, one per wheel, each reaching in
  // from its wheel toward the centre line
  const halfBase = wh.wheelbase_cm / 2;
  const corners = [[1, 1], [1, -1], [-1, 1], [-1, -1]];  // [front/rear, left/right]
  for (const [f, s] of corners) {
    robot.add(box(7, 2.2, 1.9, mat(0xf5c518), f * (halfBase - 1.5), s * (plateW / 2 - 1.3), rad));
  }
  // Wheels: rotate about their axles (y). Left front, right front, left rear,
  // right rear; the two on a side share a channel and turn alike.
  const wheelMat = mat(0x22262b, { roughness: 0.95 }), hubMat = mat(0xf5c518);
  const wheels = corners.map(([f, s]) => {
    const g = new THREE.Group(); g.position.set(f * halfBase, s * wh.track_cm / 2, rad);
    g.userData.left = s > 0;
    const tyre = new THREE.Mesh(new THREE.CylinderGeometry(rad, rad, wheelW, 32), wheelMat); tyre.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(rad * 0.55, rad * 0.55, wheelW + 0.1, 6), hubMat);
    const spoke = box(rad * 1.6, wheelW + 0.15, 0.5, mat(0xffffff));
    g.add(tyre, hub, spoke); robot.add(g); return g;
  });
  // Carrier PCB r2: 100 x 100 mm on standoffs, its top edge at the robot's front (board.toml)
  const pcbZ = plateZ + 1.5, pcbX = ch.front_overhang_cm - 5 - 0.5;
  const pcb = new THREE.Group(); pcb.position.set(pcbX, 0, pcbZ); robot.add(pcb);
  pcb.add(box(10, 10, 0.16, mat(0x14532d, { roughness: 0.5 })));
  for (const [x, y] of [[4.6, 4.6], [4.6, -4.6], [-4.6, 4.6], [-4.6, -4.6]])
    robot.add(box(0.5, 0.5, 1.5, mat(0xd4af37, { metalness: 0.7 }), pcbX + x, y, plateZ + 0.9));
  const module = (sx, sy, color, x, y, h = 0.5) => pcb.add(box(sx, sy, h, mat(color), x, y, 0.08 + h / 2));
  module(6.2, 2.5, 0x1e40af, -1.8, -2.4, 0.4);   // PCA9685
  module(2.0, 2.0, 0x1e3a8a, 1.6, 1.0, 0.3);     // TCA9548A
  module(2.0, 2.0, 0xb91c1c, 1.6, -1.6, 0.3);    // TB6612FNG
  module(4.3, 2.1, 0x1d4ed8, -2.6, 2.6, 1.2);    // buck module
  module(1.0, 0.8, 0x111111, 3.6, 3.6, 0.6);     // power switch

  // RCWL-1601 rangefinders at the plant's mounts: 40 x 18 mm board, two transducers
  const sensorZ = plateZ + 2.4;
  const rcwl = (m) => {
    const g = new THREE.Group();
    g.position.set(m.x_cm, m.y_cm, sensorZ); g.rotation.z = m.heading_deg * Math.PI / 180; robot.add(g);
    g.add(box(0.16, 4.0, 1.8, mat(0x166534)));
    for (const y of [-1.0, 1.0]) { const tr = cylZ(0.8, 1.2, mat(0xc0c4c8, { metalness: 0.8, roughness: 0.35 })); tr.rotation.set(0, Math.PI / 2, 0); tr.position.set(0.68, y, 0); g.add(tr); }
    g.add(box(0.8, 3.0, 0.3, mat(0x9aa1a9), -0.4, 0, -1.05));
    return g;
  };
  const rangeMounts = { front: R.rangefinders.front, rear: R.rangefinders.rear };
  rcwl(rangeMounts.front); rcwl(rangeMounts.rear);
  // Their rays, drawn in the world frame each frame; a 15 degree cone shows the beam.
  const beams = {};
  for (const k of ["front", "rear"]) {
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(1, 0, 0)]),
      new THREE.LineBasicMaterial({ color: 0x2563eb }));
    const coneGeo = new THREE.ConeGeometry(Math.tan(15 * Math.PI / 180), 1, 32, 1, true);
    coneGeo.translate(0, -0.5, 0); coneGeo.rotateZ(Math.PI / 2);
    const cone = new THREE.Mesh(coneGeo, new THREE.MeshBasicMaterial({ color: 0x2563eb, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false }));
    const hit = new THREE.Mesh(new THREE.SphereGeometry(0.9, 16, 10), new THREE.MeshBasicMaterial({ color: 0x2563eb }));
    scene.add(line, cone, hit); beams[k] = { line, cone, hit };
  }
  // Floor sensors at the plant's mounts, under the plate, looking down
  const floorDots = {};
  for (const k of ["front", "rear"]) {
    const m = R.floor_sensors[k];
    robot.add(box(1.4, 1.0, 0.16, mat(0x1e3a8a), m.x_cm, m.y_cm, 1.4));
    const g = new THREE.ConeGeometry(0.6, 1.2, 16, 1, true); g.rotateX(-Math.PI / 2); g.translate(0, 0, 0.6);
    const spot = new THREE.Mesh(new THREE.CircleGeometry(0.9, 24), new THREE.MeshBasicMaterial({ color: 0x16a34a }));
    spot.position.set(m.x_cm, m.y_cm, 0.08); robot.add(spot); floorDots[k] = spot;
  }
  // Pan/tilt head with the XIAO ESP32-S3 Sense. The axes and the lens are
  // plant.yaml's camera figures (estimates); the servos and boards drawn
  // around them are nominal sizes.
  const C = R.camera;
  const pan = new THREE.Group(); pan.position.set(R.camera.pan_axis.x_cm, R.camera.pan_axis.y_cm, R.camera.pan_axis.z_cm); robot.add(pan);
  pan.add(box(2.3, 1.2, 2.9, mat(0x1d4ed8), 0, 0, 1.45));                 // pan SG90
  const tilt = new THREE.Group(); tilt.position.set(C.tilt_axis.x_cm, C.tilt_axis.y_cm, C.tilt_axis.z_cm); pan.add(tilt);
  tilt.add(box(1.2, 3.2, 2.3, mat(0x1d4ed8), -0.2, 0, 0));                // tilt SG90
  const head = box(0.4, 2.95, 2.4, mat(0x1f2937), 0.7, 0, 0.6); tilt.add(head);  // head board
  tilt.add(box(0.2, 2.1, 1.75, mat(0x4b5563), 0.95, 0, 0.5));             // XIAO
  const lens = cylZ(0.35, 0.4, mat(0x0b0f14, { metalness: 0.6, roughness: 0.2 }));
  const L = C.lens;
  lens.rotation.set(0, Math.PI / 2, 0); lens.position.set(L.x_cm - 0.25, L.y_cm, L.z_cm); tilt.add(lens);
  // The head camera: an eye at the lens, looking along the tilt group's +x,
  // with the field of view and aspect the plant renders with (QVGA is 4:3; the
  // diagonal field of view is an estimate).
  const [aw, ah] = C.aspect, HEAD_ASPECT = aw / ah;
  const vfov = 2 * Math.atan(Math.tan(R.camera.fov_diag_deg * Math.PI / 360) * ah / Math.hypot(aw, ah)) * 180 / Math.PI;
  const headCam = new THREE.PerspectiveCamera(vfov, HEAD_ASPECT, 0.3, 3000);
  const eye = new THREE.Object3D(); eye.position.set(L.x_cm, L.y_cm, L.z_cm); tilt.add(eye);
  const ahead = new THREE.Object3D(); ahead.position.set(L.x_cm + 10, L.y_cm, L.z_cm); tilt.add(ahead);
  const camUp = new THREE.Object3D(); camUp.position.set(L.x_cm, L.y_cm, L.z_cm + 1); tilt.add(camUp);
  const camBox = document.getElementById("headcam");
  const chassisBox = box(plateL, ch.width_cm, 0.1, new THREE.MeshBasicMaterial({ color: 0xdc2626, transparent: true, opacity: 0 }),
    (ch.front_overhang_cm - ch.rear_overhang_cm) / 2, 0, 0.12);
  robot.add(chassisBox);

  // ---- cameras
  let mode = "orbit";
  const target = new THREE.Vector3(FR[0].x_cm, FR[0].y_cm, 4);
  function placeOrbit() {
    controls.target.copy(target);
    camera.position.set(target.x + 6, target.y - 60, 34);
  }
  placeOrbit();
  const resize = () => {
    const w = host.clientWidth, h = host.clientHeight;
    renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(host); resize();

  const v3 = new THREE.Vector3();
  return {
    setView(v) {
      mode = v; controls.enabled = v !== "chase";
      if (v === "orbit") placeOrbit();
      if (v === "top") { controls.target.copy(target); camera.position.set(target.x, target.y - 0.01, Math.max(140, extent * 1.4)); }
    },
    draw(p) {
      const h = p.heading_deg * Math.PI / 180;
      robot.position.set(p.x_cm, p.y_cm, 0); robot.rotation.z = h;
      for (const w of wheels) w.rotation.y = (w.userData.left ? p.wl : p.wr) ?? 0;
      const hs = HEAD[lastAt(HEAD, t)];
      pan.rotation.z = -(hs?.pan ?? 0) * Math.PI / 180;  // pan + = right: clockwise from above
      tilt.rotation.y = -(hs?.tilt ?? 0) * Math.PI / 180;
      chassisBox.material.opacity = p.collided ? 0.6 : 0;
      for (const k of ["front", "rear"]) {
        const m = rangeMounts[k], b = beams[k];
        const a = h + m.heading_deg * Math.PI / 180;
        const sx = p.x_cm + m.x_cm * Math.cos(h) - m.y_cm * Math.sin(h);
        const sy = p.y_cm + m.x_cm * Math.sin(h) + m.y_cm * Math.cos(h);
        const v = p.range_cm?.[k];
        const show = !!p.range_cm;
        const len = v ?? 25;  // no echo: a short faint stub
        const color = v == null ? 0x8d98a5 : k === "front" && v < STOP_THRESHOLD_CM ? 0xdc2626 : k === "front" ? 0x2563eb : 0xea580c;
        b.line.visible = show; b.hit.visible = show && v != null;
        // Seen down its axis from the chase camera the cone would fill the view.
        b.cone.visible = b.hit.visible && mode !== "chase";
        const pos = b.line.geometry.attributes.position;
        pos.setXYZ(0, sx, sy, sensorZ); pos.setXYZ(1, sx + Math.cos(a) * len, sy + Math.sin(a) * len, sensorZ); pos.needsUpdate = true;
        b.line.material.color.setHex(color); b.cone.material.color.setHex(color); b.hit.material.color.setHex(color);
        b.line.material.transparent = v == null; b.line.material.opacity = v == null ? 0.4 : 1;
        // The cone hints at the beam's spread near the sensor; the line is the reading.
        const cl = Math.min(len, 30);
        b.cone.position.set(sx, sy, sensorZ); b.cone.rotation.z = a; b.cone.scale.set(cl, cl, cl);
        b.hit.position.set(sx + Math.cos(a) * len, sy + Math.sin(a) * len, sensorZ);
      }
      for (const k of ["front", "rear"]) floorDots[k].material.color.setHex(!p.floor ? 0x8d98a5 : p.floor[k] ? 0x16a34a : 0xdc2626);
      doneGeo.setDrawRange(0, p.idx + 1);
      // camera follow
      const prev = target.clone();
      target.set(p.x_cm, p.y_cm, 4);
      if (mode === "chase") {
        camera.position.set(p.x_cm - Math.cos(h) * 45, p.y_cm - Math.sin(h) * 45, 24);
        camera.lookAt(v3.set(p.x_cm + Math.cos(h) * 20, p.y_cm + Math.sin(h) * 20, 2));
      } else {
        const d = target.clone().sub(prev);
        camera.position.add(d); controls.target.add(d); controls.update();
      }
      sun.position.set(p.x_cm - 120, p.y_cm - 160, 260); sun.target.position.set(p.x_cm, p.y_cm, 0);
      renderer.setScissorTest(false);
      const W = host.clientWidth, H = host.clientHeight;
      renderer.setViewport(0, 0, W, H);
      renderer.render(scene, camera);
      camBox.style.display = camOn ? "block" : "none";
      if (camOn) {
        robot.updateMatrixWorld(true);
        const e = eye.getWorldPosition(new THREE.Vector3());
        const a = ahead.getWorldPosition(new THREE.Vector3());
        headCam.position.copy(e);
        headCam.up.copy(camUp.getWorldPosition(new THREE.Vector3()).sub(e).normalize());
        headCam.lookAt(a);
        const iw = Math.round(Math.min(320, W * 0.36)), ih = Math.round(iw / HEAD_ASPECT);
        const ix = W - iw - 10, iy = H - ih - 10;   // GL viewport origin is bottom-left
        Object.assign(camBox.style, { width: iw + "px", height: ih + "px" });
        renderer.setScissorTest(true);
        renderer.setScissor(ix, iy, iw, ih); renderer.setViewport(ix, iy, iw, ih);
        const beamsShown = Object.values(beams).map((b) => [b.cone.visible, b.line.visible, b.hit.visible]);
        // The beams are an annotation, not something the camera would see.
        for (const b of Object.values(beams)) { b.cone.visible = b.line.visible = b.hit.visible = false; }
        renderer.render(scene, headCam);
        Object.values(beams).forEach((b, i) => { [b.cone.visible, b.line.visible, b.hit.visible] = beamsShown[i]; });
        renderer.setScissorTest(false);
        renderer.setViewport(0, 0, W, H);
      }
    },
    tick() { if (mode !== "chase") { controls.update(); } },
  };
}
