// "Walk the scan" -- interactive 3D mission playback + free-fly/orbit SLAM viewer.
// Procedural geometry only: occupancy grid -> floor + instanced wall blocks,
// per-gas 0.25 m spatial heatmaps -> instanced translucent floor tiles,
// path.csv -> smoothly interpolated rover marker + breadcrumb trail, and crack
// markers colored by the fixed Nord severity palette.
(() => {
  const OCC_THRESH = 50, UNKNOWN = -1;
  const SEV_COLOR = { severe: 0xff7b7b, moderate: 0xf3d66b, minor: 0x8fd6a5, unknown: 0x8d8d97 };
  const LEVEL_COLOR = { ok: 0x8fd6a5, warn: 0xf3d66b, danger: 0xff7b7b };
  const WALL_H = 2.2;

  const qs = new URLSearchParams(location.search);
  const missionId = qs.get("m");
  const $ = (s) => document.querySelector(s);
  if (missionId) $("#back-link").href = `/#m=${encodeURIComponent(missionId)}`;

  function b64ToInt8(b64) {
    const bin = atob(b64), n = bin.length, out = new Int8Array(n);
    for (let i = 0; i < n; i++) {
      const u = bin.charCodeAt(i);
      out[i] = u > 127 ? u - 256 : u;
    }
    return out;
  }

  function fmtTime(sec) {
    const s = Math.max(0, Math.round(sec || 0));
    const m = Math.floor(s / 60), r = s % 60;
    return `${String(m).padStart(2, "0")}:${String(r).padStart(2, "0")}`;
  }

  function esc(s) {
    return String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
  }

  function sensorLevel(hm, val, explicitLvl) {
    if (explicitLvl) return explicitLvl;
    if (val === undefined || val === null || !hm?.thresholds) return "ok";
    const { warn, danger } = hm.thresholds;
    if (warn == null || danger == null) return "ok";
    if (hm.direction === "low") return val <= danger ? "danger" : val <= warn ? "warn" : "ok";
    return val >= danger ? "danger" : val >= warn ? "warn" : "ok";
  }

  function b64ToBytes(b64) {
    return Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
  }

  async function loadMission() {
    if (!missionId) throw new Error("no ?m=<mission id> given");
    const [grid, report, skeleton, robot] = await Promise.all([
      fetch(`/api/missions/${encodeURIComponent(missionId)}/grid.json`).then((r) => r.json()),
      fetch(`/api/missions/${encodeURIComponent(missionId)}/report.json`).then((r) => r.json()),
      fetch(`/api/missions/${encodeURIComponent(missionId)}/skeleton.json`).then((r) => r.ok ? r.json() : { segments: [] }),
      fetch("/static/robot.json").then((r) => (r.ok ? r.json() : null)).catch(() => null),
    ]);
    grid.cells = b64ToInt8(grid.cells_b64);
    // only missions made by scripts/video_to_mission.py have a camera voxel map
    let voxels = null;
    if (report.mission?.mapping) {
      voxels = await fetch(`/api/missions/${encodeURIComponent(missionId)}/file/voxels.json`)
        .then((r) => (r.ok ? r.json() : null)).catch(() => null);
    }
    return { grid, report, skeleton, voxels, robot };
  }

  function cellToWorld(grid, col, row) {
    return [grid.origin_x + (col + 0.5) * grid.resolution, grid.origin_y + (row + 0.5) * grid.resolution];
  }

  function poolGrid(grid, maxSide = 360) {
    const { width: w, height: h, cells } = grid;
    const factor = Math.max(1, Math.ceil(Math.max(w, h) / maxSide));
    const pw = Math.ceil(w / factor), ph = Math.ceil(h / factor);
    const occ = new Uint8Array(pw * ph);
    const free = new Uint8Array(pw * ph);
    for (let y = 0; y < h; y++) {
      const py = (y / factor) | 0;
      for (let x = 0; x < w; x++) {
        const v = cells[y * w + x];
        if (v === UNKNOWN) continue;
        const px = (x / factor) | 0, pi = py * pw + px;
        if (v >= OCC_THRESH) occ[pi] = 1; else free[pi] = 1;
      }
    }
    return { pw, ph, factor, occ, free };
  }

  function nearestFreeSpawn(pooled, grid, cell) {
    const cx = pooled.pw >> 1, cy = pooled.ph >> 1;
    for (let r = 0; r < Math.max(pooled.pw, pooled.ph); r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
          const x = cx + dx, y = cy + dy;
          if (x < 0 || y < 0 || x >= pooled.pw || y >= pooled.ph) continue;
          const i = y * pooled.pw + x;
          if (pooled.free[i] && !pooled.occ[i]) {
            const [wx, wy] = cellToWorld({ origin_x: grid.origin_x, origin_y: grid.origin_y, resolution: cell }, x, y);
            return { x: wx, z: -wy };
          }
        }
      }
    }
    return null;
  }

  function buildSkeleton(THREE, skeleton) {
    const n = skeleton.segments.length;
    const pos = new Float32Array(n * 2 * 3);
    for (let i = 0; i < n; i++) {
      const [[x0, y0], [x1, y1]] = skeleton.segments[i];
      pos.set([x0, 1.0, -y0, x1, 1.0, -y1], i * 6);
    }
    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    const lines = new THREE.LineSegments(geom, new THREE.LineBasicMaterial({ color: 0x5aa9ff, linewidth: 2 }));
    lines.visible = false;
    return lines;
  }

  // True 3D voxels coloured from the video. Sorted by height, so cutting the roof
  // away is just drawing fewer instances. Unlit material preserves real RGB colors.
  function buildVoxels(THREE, vox) {
    if (!vox || !vox.count) return null;
    const ijkRaw = b64ToBytes(vox.ijk_b64);
    const ijk = new Int16Array(ijkRaw.buffer, ijkRaw.byteOffset, vox.count * 3);
    const rgb = b64ToBytes(vox.rgb_b64);
    const order = Array.from({ length: vox.count }, (_, i) => i).sort((a, b) => ijk[a * 3 + 2] - ijk[b * 3 + 2]);
    const s = vox.size, [ox, oy, oz] = vox.origin;
    const mesh = new THREE.InstancedMesh(
      new THREE.BoxGeometry(s * 0.98, s * 0.98, s * 0.98),
      new THREE.MeshBasicMaterial({ color: 0xffffff }), vox.count);
    const m = new THREE.Matrix4(), col = new THREE.Color(), tops = new Float32Array(vox.count);
    let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;
    order.forEach((v, i) => {
      const wx = ox + (ijk[v * 3] + 0.5) * s;
      const z = oz + (ijk[v * 3 + 2] + 0.5) * s;
      const wz = -(oy + (ijk[v * 3 + 1] + 0.5) * s);
      m.makeTranslation(wx, z, wz);
      mesh.setMatrixAt(i, m);
      mesh.setColorAt(i, col.setRGB(rgb[v * 3] / 255, rgb[v * 3 + 1] / 255, rgb[v * 3 + 2] / 255));
      tops[i] = z;
      if (wx < minX) minX = wx; if (wx > maxX) maxX = wx;
      if (wz < minZ) minZ = wz; if (wz > maxZ) maxZ = wz;
    });
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    mesh.frustumCulled = false;
    const cut = (h) => {
      let lo = 0, hi = vox.count;
      while (lo < hi) { const mid = (lo + hi) >> 1; if (tops[mid] <= h) lo = mid + 1; else hi = mid; }
      mesh.count = lo;
    };
    return { mesh, cut, min: tops[0], max: tops[vox.count - 1], size: s, bounds: { minX, maxX, minZ, maxZ } };
  }

  function buildRefGrid(THREE, bounds) {
    const cx = (bounds.minX + bounds.maxX) / 2;
    const cz = (bounds.minZ + bounds.maxZ) / 2;
    const span = Math.max(bounds.maxX - bounds.minX, bounds.maxZ - bounds.minZ, 12) + 16;
    const step = 2.0;
    const size = Math.ceil(span / step) * step;
    const divisions = Math.max(4, Math.round(size / step));
    const g = new THREE.GridHelper(size, divisions, 0x8d8d97, 0x55555d);
    g.position.set(cx, 0.0, cz);
    const mats = Array.isArray(g.material) ? g.material : [g.material];
    for (const mt of mats) { mt.transparent = true; mt.opacity = 0.55; }
    return g;
  }

  // The real robot, at true size: static/robot.json is made from the CAD URDF by
  // scripts/urdf_to_robot.py. Falls back to a plain block if that file is missing.
  function buildRobotModel(THREE, robot) {
    const g = new THREE.Group();
    if (!robot?.parts?.length) {
      const body = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.24, 0.48),
        new THREE.MeshStandardMaterial({ color: 0x5aa9ff, roughness: 0.6 }));
      body.position.y = 0.16;
      g.add(body);
      return g;
    }
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), col = new THREE.Color();
    for (const cyl of [false, true]) {
      const parts = robot.parts.filter((p) => p.cyl === cyl);
      if (!parts.length) continue;
      const mesh = new THREE.InstancedMesh(
        cyl ? new THREE.CylinderGeometry(0.5, 0.5, 1, 20) : new THREE.BoxGeometry(1, 1, 1),
        new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.6, transparent: true }), parts.length);
      parts.forEach((p, i) => {
        m.compose(new THREE.Vector3(...p.p), q.fromArray(p.q), new THREE.Vector3(...p.s));
        mesh.setMatrixAt(i, m);
        mesh.setColorAt(i, col.set(p.c));
      });
      mesh.frustumCulled = false;
      mesh.renderOrder = 2;
      // a flat copy drawn first, ignoring depth: shows the robot through walls and roof
      const ghost = new THREE.InstancedMesh(mesh.geometry, new THREE.MeshBasicMaterial({
        color: 0x5aa9ff, transparent: true, opacity: 0.35, depthTest: false, depthWrite: false }), parts.length);
      ghost.instanceMatrix = mesh.instanceMatrix;
      ghost.frustumCulled = false;
      ghost.renderOrder = 1;
      g.add(mesh, ghost);
    }
    return g;
  }

  function buildRover(THREE, robot) {
    const g = buildRobotModel(THREE, robot);
    const lamp = new THREE.PointLight(0xffffff, 0.5, 3);     // so the robot reads against a dark scan
    lamp.position.set(0.5, 1.1, 0.5);
    g.add(lamp);
    const nose = new THREE.Mesh(                             // flat arrow on the floor: which way is forward
      new THREE.ConeGeometry(0.08, 0.2, 3),
      new THREE.MeshBasicMaterial({ color: 0xf3d66b }));
    nose.rotation.z = -Math.PI / 2;
    nose.scale.z = 0.15;
    nose.rotation.x = Math.PI / 2;
    nose.position.set(0.74, 0.05, 0);
    g.add(nose);
    const haloMat = new THREE.MeshBasicMaterial({
      color: LEVEL_COLOR.ok, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false, depthTest: false,
    });
    const halo = new THREE.Mesh(new THREE.RingGeometry(0.46, 0.62, 24), haloMat);
    halo.rotation.x = -Math.PI / 2;
    halo.position.y = 0.05;
    g.add(halo);
    g.userData.haloMat = haloMat;
    return g;
  }

  function buildGasLayer(THREE, hm) {
    if (!hm || !hm.available || !hm.cells || !hm.cells.length) return null;
    const s = hm.cell_m || 0.25;
    const geom = new THREE.PlaneGeometry(s * 0.94, s * 0.94);
    geom.rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({
      color: 0xffffff, transparent: true, opacity: 0.74, depthWrite: false,
    });
    const mesh = new THREE.InstancedMesh(geom, mat, hm.cells.length);
    const m = new THREE.Matrix4();
    const col = new THREE.Color();
    const [lo, hi] = hm.range || [0, 1];
    const span = Math.max(hi - lo, 1e-6);
    const isLowBad = hm.direction === "low";

    hm.cells.forEach(([cx, cy, val, lvl], i) => {
      const wx = hm.origin_x + (cx + 0.5) * s;
      const wy = hm.origin_y + (cy + 0.5) * s;
      m.makeTranslation(wx, 0.04, -wy);
      mesh.setMatrixAt(i, m);
      if (lvl === "danger" || lvl === "warn") {
        col.setHex(LEVEL_COLOR[lvl]);
      } else {
        const raw = Math.max(0, Math.min(1, (val - lo) / span));
        const t = isLowBad ? (1 - raw) : raw; // higher t = worse
        col.setHSL(0.56 - 0.16 * t, 0.52, 0.44 + 0.16 * t);
      }
      mesh.setColorAt(i, col);
    });
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    mesh.visible = false;
    return mesh;
  }

  function buildScene(THREE, grid, report, skeleton, robot) {
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0a0a0b);
    scene.fog = new THREE.Fog(0x0a0a0b, 22, 95);

    const pooled = poolGrid(grid);
    const cell = grid.resolution * pooled.factor;

    const tex = document.createElement("canvas");
    tex.width = pooled.pw; tex.height = pooled.ph;
    const tctx = tex.getContext("2d");
    const img = tctx.createImageData(pooled.pw, pooled.ph);
    for (let i = 0; i < pooled.pw * pooled.ph; i++) {
      let r, g, b;
      if (pooled.occ[i]) { r = 38; g = 43; b = 53; }
      else if (pooled.free[i]) { r = 236; g = 239; b = 244; }
      else { r = 59; g = 66; b = 82; }
      const o = i * 4; img.data[o] = r; img.data[o + 1] = g; img.data[o + 2] = b; img.data[o + 3] = 255;
    }
    tctx.putImageData(img, 0, 0);
    const floorTex = new THREE.CanvasTexture(tex);
    floorTex.magFilter = THREE.NearestFilter; floorTex.flipY = false;
    const floorW = pooled.pw * cell, floorD = pooled.ph * cell;
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(floorW, floorD),
      new THREE.MeshStandardMaterial({ map: floorTex, roughness: 1 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.position.set(grid.origin_x + floorW / 2, 0, -(grid.origin_y + floorD / 2));
    scene.add(floor);

    let occCount = 0;
    for (let i = 0; i < pooled.occ.length; i++) if (pooled.occ[i]) occCount++;
    const wallGeom = new THREE.BoxGeometry(cell * 0.98, WALL_H, cell * 0.98);
    const wallMat = new THREE.MeshStandardMaterial({ color: 0x6b6b74, roughness: 0.95 });
    const walls = new THREE.InstancedMesh(wallGeom, wallMat, Math.max(occCount, 1));
    const m = new THREE.Matrix4();
    let idx = 0;
    for (let row = 0; row < pooled.ph; row++) {
      for (let col = 0; col < pooled.pw; col++) {
        if (!pooled.occ[row * pooled.pw + col]) continue;
        const [wx, wy] = cellToWorld({ origin_x: grid.origin_x, origin_y: grid.origin_y, resolution: cell }, col, row);
        m.makeTranslation(wx, WALL_H / 2, -wy);
        walls.setMatrixAt(idx++, m);
      }
    }
    walls.count = idx;
    scene.add(walls);

    const skelLines = buildSkeleton(THREE, skeleton);
    scene.add(skelLines);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x0a0a0b, 0.68));
    const head = new THREE.PointLight(0xffe3c2, 1.1, 18);
    head.position.set(0, 2.2, 0);
    scene.add(head);

    // Crack markers (fixed Nord severity palette, time-gated via dt)
    const eventDt = {};
    for (const ev of report.playback?.finding_events || []) {
      eventDt[ev.id] = ev.dt;
    }
    const markers = [];
    const markerGroup = new THREE.Group();
    for (const it of report.findings.items) {
      if (!it.world_xy) continue;
      const color = SEV_COLOR[it.severity] ?? SEV_COLOR.unknown;
      const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ color, depthTest: true }));
      sprite.scale.set(0.58, 0.58, 0.58);
      sprite.position.set(it.world_xy[0], 1.15, -it.world_xy[1]);
      sprite.userData.finding = it;
      sprite.userData.dt = eventDt[it.id] ?? 0;
      markerGroup.add(sprite);
      markers.push(sprite);
    }
    scene.add(markerGroup);

    // Per-gas 3D heatmap layers
    const gasLayers = {};
    for (const [k, hm] of Object.entries(report.hazards?.heatmaps || {})) {
      const layer = buildGasLayer(THREE, hm);
      if (layer) {
        scene.add(layer);
        gasLayers[k] = layer;
      }
    }

    // Rover + interpolated breadcrumb trail (+1 slot for live interpolated head)
    const poses = report.playback?.pose_samples || [];
    const rover = buildRover(THREE, robot);
    rover.visible = poses.length > 0;
    scene.add(rover);

    const trailPos = new Float32Array((Math.max(poses.length, 1) + 1) * 3);
    poses.forEach((p, i) => trailPos.set([p[1], 0.08, -p[2]], i * 3));
    const trailAttr = new THREE.BufferAttribute(trailPos, 3);
    const trailGeom = new THREE.BufferGeometry();
    trailGeom.setAttribute("position", trailAttr);
    trailGeom.setDrawRange(0, 0);
    const trail = new THREE.Line(trailGeom, new THREE.LineBasicMaterial({ color: 0x5aa9ff }));
    scene.add(trail);

    const p0 = poses[0];
    const spawn = p0 ? { x: p0[1], z: -p0[2] }
      : nearestFreeSpawn(pooled, grid, cell) || { x: grid.origin_x + floorW / 2, z: -(grid.origin_y + floorD / 2) };

    let spawnYaw = 0;
    if (poses.length > 2) {
      const i = Math.min(poses.length - 1, 10);
      const dxw = poses[i][1] - poses[0][1], dzw = -(poses[i][2] - poses[0][2]);
      const len = Math.hypot(dxw, dzw);
      if (len > 0.2) spawnYaw = Math.atan2(-dxw / len, -dzw / len);
    }

    return { scene, markers, head, spawn, spawnYaw, floor, walls, skelLines, gasLayers, rover, trailGeom, trailAttr, poses };
  }

  function setupOrbitControls(camera, domEl, target) {
    const orbit = { yaw: 0.6, pitch: 0.72, dist: 7.0, target: target.clone() };
    let mode = null, lx = 0, ly = 0;

    domEl.addEventListener("contextmenu", (e) => e.preventDefault());
    domEl.addEventListener("pointerdown", (e) => {
      if (domEl.classList.contains("freefly")) return;
      mode = (e.button === 2 || e.shiftKey) ? "pan" : "rot";
      lx = e.clientX; ly = e.clientY;
    });
    window.addEventListener("pointermove", (e) => {
      if (!mode || domEl.classList.contains("freefly")) return;
      const dx = e.clientX - lx, dy = e.clientY - ly;
      lx = e.clientX; ly = e.clientY;
      if (mode === "rot") {
        orbit.yaw -= dx * 0.006;
        orbit.pitch = Math.max(0.15, Math.min(1.52, orbit.pitch + dy * 0.006));
      } else {
        const s = orbit.dist * 0.0018;
        const rx = Math.cos(orbit.yaw), rz = -Math.sin(orbit.yaw);
        const fx = -Math.sin(orbit.yaw), fz = -Math.cos(orbit.yaw);
        orbit.target.x -= (rx * dx - fx * dy) * s;
        orbit.target.z -= (rz * dx - fz * dy) * s;
      }
    });
    window.addEventListener("pointerup", () => { mode = null; });
    domEl.addEventListener("wheel", (e) => {
      if (domEl.classList.contains("freefly")) return;
      e.preventDefault();
      orbit.dist = Math.max(0.8, Math.min(90, orbit.dist * (1 + e.deltaY * 0.001)));
    }, { passive: false });

    return {
      orbit,
      apply() {
        const ch = Math.cos(orbit.pitch) * orbit.dist;
        camera.position.set(
          orbit.target.x + Math.sin(orbit.yaw) * ch,
          orbit.target.y + Math.sin(orbit.pitch) * orbit.dist,
          orbit.target.z + Math.cos(orbit.yaw) * ch
        );
        camera.lookAt(orbit.target);
      },
    };
  }

  function setupFreeFly(camera, domEl) {
    const state = { fwd: 0, strafe: 0, lookX: 0, lookY: 0, yaw: 0, pitch: 0 };
    const keys = new Set();
    window.addEventListener("keydown", (e) => keys.add(e.code));
    window.addEventListener("keyup", (e) => keys.delete(e.code));

    let locked = false;
    domEl.addEventListener("click", () => {
      if (domEl.classList.contains("freefly") && !locked) domEl.requestPointerLock?.();
    });
    document.addEventListener("pointerlockchange", () => {
      locked = document.pointerLockElement === domEl;
      domEl.classList.toggle("locked", locked);
    });
    document.addEventListener("mousemove", (e) => {
      if (!locked) return;
      state.yaw -= e.movementX * 0.0022;
      state.pitch = Math.max(-1.3, Math.min(1.3, state.pitch - e.movementY * 0.0022));
    });

    function joystick(el, onMove) {
      let active = false, ox = 0, oy = 0;
      const knob = el.querySelector(".knob");
      const start = (x, y) => { active = true; ox = x; oy = y; };
      const move = (x, y) => {
        if (!active) return;
        let dx = x - ox, dy = y - oy;
        const r = 36, len = Math.hypot(dx, dy);
        if (len > r) { dx = dx / len * r; dy = dy / len * r; }
        knob.style.transform = `translate(${dx}px, ${dy}px)`;
        onMove(dx / r, dy / r);
      };
      const end = () => { active = false; knob.style.transform = ""; onMove(0, 0); };
      el.addEventListener("pointerdown", (e) => { el.setPointerCapture(e.pointerId); start(e.clientX, e.clientY); });
      el.addEventListener("pointermove", (e) => move(e.clientX, e.clientY));
      el.addEventListener("pointerup", end); el.addEventListener("pointercancel", end);
    }
    joystick($("#joy-move"), (x, y) => { state.strafe = x; state.fwd = -y; });
    joystick($("#joy-look"), (x, y) => { state.lookX = x; state.lookY = y; });

    return {
      state,
      update(dt) {
        state.yaw += state.lookX * dt * 1.8;
        state.pitch = Math.max(-1.3, Math.min(1.3, state.pitch - state.lookY * dt * 1.8));
        let fwd = state.fwd, strafe = state.strafe;
        if (keys.has("KeyW") || keys.has("ArrowUp")) fwd += 1;
        if (keys.has("KeyS") || keys.has("ArrowDown")) fwd -= 1;
        if (keys.has("KeyD")) strafe += 1;
        if (keys.has("KeyA")) strafe -= 1;
        if (keys.has("ArrowLeft")) state.yaw += dt * 1.6;
        if (keys.has("ArrowRight")) state.yaw -= dt * 1.6;
        camera.rotation.set(0, 0, 0);
        camera.rotateY(state.yaw);
        camera.rotateX(state.pitch);
        const speed = 3.2 * dt;
        const forward = new THREE.Vector3(0, 0, -1).applyEuler(new THREE.Euler(0, state.yaw, 0));
        const right = new THREE.Vector3(1, 0, 0).applyEuler(new THREE.Euler(0, state.yaw, 0));
        camera.position.addScaledVector(forward, fwd * speed);
        camera.position.addScaledVector(right, strafe * speed);
      },
    };
  }

  function showFindingPanel(it) {
    document.querySelectorAll(".panel").forEach((p) => p.remove());
    const p = document.createElement("div");
    p.className = "panel";
    const img = it.overlay || it.image;
    const sevHex = { severe: "#ff7b7b", moderate: "#f3d66b", minor: "#8fd6a5", unknown: "#8d8d97" }[it.severity] || "#8d8d97";
    p.innerHTML = `<button class="close" aria-label="close">✕</button>
      <h3 style="color:${sevHex}">${esc(it.severity)} crack</h3>
      ${img ? `<img src="/api/missions/${encodeURIComponent(missionId)}/file/${esc(img)}">` : ""}
      <div>${esc(it.isrm_like)}</div>
      <div>width: ${esc(it.width ?? "—")} ${esc(it.width_unit || "")}</div>
      <div>length: ${esc(it.length)}</div>
      <div>confidence: ${esc(it.confidence ?? "—")}</div>`;
    p.querySelector(".close").onclick = () => p.remove();
    document.body.appendChild(p);
  }

  function sampleAt(arr, dt, getT) {
    if (!arr.length) return { item: null, idx: 0 };
    let lo = 0, hi = arr.length - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (getT(arr[mid]) <= dt) lo = mid; else hi = mid - 1;
    }
    return { item: arr[lo], idx: lo };
  }

  function lerpAngle(a, b, t) {
    let d = b - a;
    while (d > Math.PI) d -= 2 * Math.PI;
    while (d < -Math.PI) d += 2 * Math.PI;
    return a + d * t;
  }

  function interpolatePose(poses, dt) {
    if (!poses.length) return null;
    const { item: p0, idx } = sampleAt(poses, dt, (x) => x[0]);
    if (idx + 1 >= poses.length || dt <= p0[0]) {
      return { x: p0[1], y: p0[2], yaw: p0[3], idx };
    }
    const p1 = poses[idx + 1];
    const span = Math.max(p1[0] - p0[0], 1e-6);
    const t = Math.max(0, Math.min(1, (dt - p0[0]) / span));
    return {
      x: p0[1] + (p1[1] - p0[1]) * t,
      y: p0[2] + (p1[2] - p0[2]) * t,
      yaw: lerpAngle(p0[3], p1[3], t),
      idx,
    };
  }

  function updateGasLegend(hm) {
    const el = $("#gas-legend");
    if (!hm || !hm.available) { el.hidden = true; el.innerHTML = ""; return; }
    const [lo, hi] = hm.range || [0, 0];
    const isLow = hm.direction === "low";
    const th = hm.thresholds;
    const thTxt = th && th.warn != null && th.danger != null
      ? `warn ${th.warn} · danger ${th.danger} ${esc(hm.unit)}`
      : "";
    const fileLink = hm.file
      ? `<a href="/api/missions/${encodeURIComponent(missionId)}/file/${esc(hm.file)}" target="_blank">Open 2D PNG heatmap ↗</a>`
      : "";
    el.innerHTML =
      `<div><b>${esc(hm.label)}</b> (${esc(hm.sensor)})</div>` +
      `<div class="ramp"></div>` +
      `<div class="ramp-labels"><span>${isLow ? hi : lo} ${esc(hm.unit)}</span><span>${isLow ? lo : hi} ${esc(hm.unit)}</span></div>` +
      (thTxt ? `<div>${thTxt}${isLow ? " (lower = worse)" : ""}</div>` : "") +
      `<div style="margin-top:3px;opacity:.8">${$("#gas-sim").hidden ? esc(hm.screening_note || "uncalibrated screening flag") : "simulated, not measured"}</div>` +
      fileLink;
    el.hidden = false;
  }

  function setupGasUI(report, gasLayers) {
    const btns = $("#gas-btns");
    if (report.mission.env_simulated) $("#gas-sim").hidden = false;
    const heatmaps = report.hazards?.heatmaps || {};
    const mkBtn = (key, text, disabled, title) => {
      const b = document.createElement("button");
      b.type = "button";
      b.className = "view-toggle" + (key === "" ? " active" : "");
      b.textContent = text;
      b.disabled = !!disabled;
      if (title) b.title = title;
      b.onclick = () => {
        btns.querySelectorAll("button").forEach((x) => x.classList.remove("active"));
        b.classList.add("active");
        for (const [k, layer] of Object.entries(gasLayers)) layer.visible = (k === key);
        updateGasLegend(key ? heatmaps[key] : null);
      };
      btns.appendChild(b);
    };
    mkBtn("", "Off", false, "Hide gas overlay");
    const short = { ch4_pct: "CH4", co_ppm: "CO", o2_pct: "O2", h2s_ppm: "H2S", temp_c: "Temp" };
    for (const [k, hm] of Object.entries(heatmaps)) {
      const ok = hm.available && gasLayers[k];
      mkBtn(k, ok ? short[k] || k : `${short[k] || k} (n/a)`, !ok,
        ok ? `${hm.label} (${hm.sensor}) [${hm.range[0]}–${hm.range[1]} ${hm.unit}]` : (hm.reason || "not recorded"));
    }
  }

  function renderTelem(report, envSample) {
    const heatmaps = report.hazards?.heatmaps || {};
    const el = $("#telem");
    const rows = [];
    for (const [k, hm] of Object.entries(heatmaps)) {
      const val = envSample?.readings?.[k];
      const has = val !== undefined && val !== null;
      const lvl = has ? sensorLevel(hm, val, envSample?.levels?.[k]) : "na";
      rows.push(`<div class="telem-row"><span title="${esc(hm.sensor)}">${esc(hm.label)}</span>` +
        `<span class="telem-val ${lvl}">${has ? `${val} ${esc(hm.unit)}` : "not recorded"}</span></div>`);
    }
    el.innerHTML = rows.join("");
  }

  async function main() {
    const THREE = window.THREE;
    const canvas = $("#scene");
    let data;
    try {
      data = await loadMission();
    } catch (e) {
      $("#loading").textContent = `couldn't load this mission's scan: ${e.message}`;
      return;
    }
    $("#mission-title").textContent = `Walk the scan — ${data.report.mission.name || missionId}`;
    const { scene, markers, head, spawn, spawnYaw, floor, walls, skelLines, gasLayers, rover, trailGeom, trailAttr, poses } =
      buildScene(THREE, data.grid, data.report, data.skeleton, data.robot);

    setupGasUI(data.report, gasLayers);
    const vox = buildVoxels(THREE, data.voxels);
    let refGrid = null;
    if (vox) {
      scene.add(vox.mesh);
      refGrid = buildRefGrid(THREE, vox.bounds);
      scene.add(refGrid);
      const plyLink = $("#ply-link");
      if (plyLink) {
        plyLink.hidden = false;
        plyLink.href = `/api/missions/${encodeURIComponent(missionId)}/file/cloud.ply`;
      }
    }

    const toggle = $("#view-toggle");
    if (!data.skeleton.segments.length) { toggle.disabled = true; toggle.title = "No map to skeletonize yet"; }
    let skeletonMode = false;
    const modeNote = $("#mode-note"), voxOn = $("#vox-on"), mapping = data.report.mission.mapping;
    const showMode = () => {
      const camMap = !!vox && voxOn && voxOn.checked;
      walls.visible = !skeletonMode && !camMap;
      floor.visible = !camMap;
      if (vox) vox.mesh.visible = !skeletonMode && camMap;
      if (refGrid) refGrid.visible = camMap;
      skelLines.visible = skeletonMode;
      scene.background = new THREE.Color(0x0a0a0b);
      scene.fog = new THREE.Fog(0x0a0a0b, camMap ? 45 : 22, camMap ? 180 : 95);
      toggle.textContent = skeletonMode ? "Wall view" : "Skeleton view";
      modeNote.textContent = skeletonMode
        ? "centreline of the explored drives — for reading the layout fast, not wall shape"
        : camMap
          ? `3D RGB voxels (${data.voxels.count.toLocaleString()} cubes, OpenCV SfM). ${mapping.scale_is_real
            ? `Size set from the ${mapping.scale_source}.` : "Size is a GUESS: no measurement was given."}`
          : `walls are extruded from the 2D ${mapping ? "camera map" : "map"} — not a true 3D mesh`;
    };
    toggle.onclick = () => { skeletonMode = !skeletonMode; showMode(); };
    if (vox && voxOn) {
      const cutEl = $("#vox-cut");
      $("#vox-bar").hidden = false;
      cutEl.min = vox.min; cutEl.max = vox.max + vox.size; cutEl.step = vox.size;
      cutEl.value = Math.min(3.5, vox.max + vox.size); // show full walls + frames by default; slide down to cut roof
      cutEl.oninput = () => {
        vox.cut(parseFloat(cutEl.value));
        $("#vox-cut-val").textContent = `${parseFloat(cutEl.value).toFixed(1)} m`;
      };
      cutEl.oninput();
      voxOn.onchange = showMode;
    }
    showMode();

    const camera = new THREE.PerspectiveCamera(65, innerWidth / innerHeight, 0.1, 250);
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setSize(innerWidth, innerHeight);
    addEventListener("resize", () => {
      camera.aspect = innerWidth / innerHeight; camera.updateProjectionMatrix();
      renderer.setSize(innerWidth, innerHeight);
    });

    const orbitCtl = setupOrbitControls(camera, canvas, new THREE.Vector3(spawn.x, 0.3, spawn.z));
    const flyCtl = setupFreeFly(camera, canvas);
    flyCtl.state.yaw = spawnYaw;
    let freeFly = false;

    // Opening view: stand behind the rover and look towards the middle of the map, far enough to see it.
    let homeYaw = 0.6, homeDist = 7.0, homePitch = 0.72;
    if (vox) {
      const b = vox.bounds, dx = (b.minX + b.maxX) / 2 - spawn.x, dz = (b.minZ + b.maxZ) / 2 - spawn.z;
      if (Math.hypot(dx, dz) > 1) homeYaw = Math.atan2(-dx, -dz);
      homePitch = 0.45;
      homeDist = Math.max(7, Math.min(13, Math.max(b.maxX - b.minX, b.maxZ - b.minZ) * 0.6));
    }
    const resetOrbit = (pitch = homePitch, dist = homeDist) => {
      if (freeFly) camToggle.onclick();
      orbitCtl.orbit.yaw = homeYaw;
      orbitCtl.orbit.pitch = pitch;
      orbitCtl.orbit.dist = dist;
      const rx = rover.visible ? rover.position.x : spawn.x;
      const rz = rover.visible ? rover.position.z : spawn.z;
      orbitCtl.orbit.target.set(rx, 0.3, rz);
    };
    $("#reset-btn").onclick = () => resetOrbit();
    orbitCtl.orbit.yaw = homeYaw; orbitCtl.orbit.dist = homeDist; orbitCtl.orbit.pitch = homePitch;
    $("#robot-btn").onclick = () => { resetOrbit(0.5, 1.5); orbitCtl.orbit.target.y = 0.15; followEl.checked = true; };
    $("#robot-btn").disabled = !rover.visible;
    $("#top-btn").onclick = () => resetOrbit(1.50, 26.0);

    const camToggle = $("#cam-toggle");
    camToggle.onclick = () => {
      freeFly = !freeFly;
      canvas.classList.toggle("freefly", freeFly);
      camToggle.textContent = freeFly ? "Orbit mode" : "Free-fly mode";
      $("#joy-move").style.display = freeFly ? "block" : "none";
      $("#joy-look").style.display = freeFly ? "block" : "none";
      $("#prompt").textContent = freeFly
        ? "Click to look around · WASD / arrows to move · click a crack dot"
        : "Drag to orbit · Right-drag / Shift+drag to pan · Scroll to zoom · Space play/pause";
      if (freeFly) {
        const dir = new THREE.Vector3();
        camera.getWorldDirection(dir);
        flyCtl.state.yaw = Math.atan2(-dir.x, -dir.z);
        flyCtl.state.pitch = Math.max(-1.3, Math.min(1.3, Math.asin(Math.max(-1, Math.min(1, dir.y)))));
        camera.position.set(rover.visible ? rover.position.x : spawn.x, 1.6, rover.visible ? rover.position.z : spawn.z);
      } else {
        document.exitPointerLock?.();
      }
    };

    // Playback state
    const pb = data.report.playback || { available: false };
    const envSamples = pb.env_samples || [];
    const duration = pb.duration_s || 0;
    const scrub = $("#pb-scrub"), playBtn = $("#pb-play"), timeEl = $("#pb-time"),
      speedEl = $("#pb-speed"), followEl = $("#pb-follow"), allCracksEl = $("#pb-all-cracks");

    if (!pb.available || !poses.length) {
      $("#playback-bar").style.display = "none";
      allCracksEl.checked = true;
    } else {
      scrub.max = String(duration);
    }

    let curT = 0, playing = false, lastTipIdx = -1;
    function applyPlayback(t) {
      curT = Math.max(0, Math.min(duration, t));
      scrub.value = String(curT);
      timeEl.textContent = `${fmtTime(curT)} / ${fmtTime(duration)}`;

      const interp = interpolatePose(poses, curT);
      if (interp) {
        rover.position.set(interp.x, 0, -interp.y);
        rover.rotation.y = interp.yaw;
        // Restore prior tip slot so forward/back scrubbing never corrupts poses.
        if (lastTipIdx >= 0 && lastTipIdx < poses.length) {
          trailAttr.setXYZ(lastTipIdx, poses[lastTipIdx][1], 0.08, -poses[lastTipIdx][2]);
        }
        const count = interp.idx + 1;
        trailAttr.setXYZ(count, interp.x, 0.08, -interp.y);
        lastTipIdx = count;
        trailAttr.needsUpdate = true;
        trailGeom.setDrawRange(0, count + 1);
        if (followEl.checked && !freeFly) orbitCtl.orbit.target.set(interp.x, orbitCtl.orbit.target.y, -interp.y);
      }

      const { item: es } = sampleAt(envSamples, curT, (x) => x.dt);
      renderTelem(data.report, es);
      if (rover.userData.haloMat) {
        rover.userData.haloMat.color.setHex(es ? LEVEL_COLOR[es.level] ?? LEVEL_COLOR.ok : SEV_COLOR.unknown);
      }

      const showAll = allCracksEl.checked || !pb.available;
      for (const mk of markers) mk.visible = showAll || mk.userData.dt <= curT;
    }

    const togglePlay = () => {
      if (!pb.available || duration <= 0) return;
      if (curT >= duration) curT = 0;
      playing = !playing;
      playBtn.textContent = playing ? "⏸ Pause" : "▶ Play";
    };
    playBtn.onclick = togglePlay;
    scrub.oninput = () => { playing = false; playBtn.textContent = "▶ Play"; applyPlayback(parseFloat(scrub.value)); };
    allCracksEl.onchange = () => applyPlayback(curT);
    window.addEventListener("keydown", (e) => {
      if (freeFly || e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
      if (e.code === "Space") { e.preventDefault(); togglePlay(); }
    });
    applyPlayback(0);

    // Track drag distance so orbiting doesn't falsely trigger a crack marker click.
    const raycaster = new THREE.Raycaster();
    let downX = 0, downY = 0;
    canvas.addEventListener("pointerdown", (e) => { downX = e.clientX; downY = e.clientY; });
    canvas.addEventListener("pointerup", (e) => {
      if (document.pointerLockElement === canvas) {
        raycaster.setFromCamera({ x: 0, y: 0 }, camera);
      } else {
        if (Math.hypot(e.clientX - downX, e.clientY - downY) > 6) return;
        const x = (e.clientX / innerWidth) * 2 - 1, y = -(e.clientY / innerHeight) * 2 + 1;
        raycaster.setFromCamera({ x, y }, camera);
      }
      const hit = raycaster.intersectObjects(markers.filter((m) => m.visible))[0];
      if (hit) showFindingPanel(hit.object.userData.finding);
    });

    $("#loading").remove();
    let last = performance.now();
    function tick(now) {
      const dt = Math.min(0.05, (now - last) / 1000); last = now;
      if (playing && duration > 0) {
        const next = curT + dt * parseFloat(speedEl.value || "1");
        if (next >= duration) { playing = false; playBtn.textContent = "▶ Play"; applyPlayback(duration); }
        else applyPlayback(next);
      }
      if (freeFly) flyCtl.update(dt);
      else orbitCtl.apply();
      head.position.set(camera.position.x, camera.position.y + 0.5, camera.position.z);
      renderer.render(scene, camera);
      requestAnimationFrame(tick);
    }
    requestAnimationFrame(tick);
  }

  main();
})();
