/*
 * mini3d.js: 3D mini map (three.js). SLAM point cloud coloured by height, latest lidar scan,
 * flown path, planned path and the drone, all in the nav frame from window.liveHub.
 *
 * Frames: nav is NED (x north, y east, z down). three.js is Y-up; we use
 *   three.x = east, three.y = up, three.z = south   ->   (x, y, z)_ned -> (y, -z, -x)
 */
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const hub = window.liveHub;
const box = document.getElementById("slamMiniMap");
const canvas = document.getElementById("mini3dCanvas");
const info = document.getElementById("mini3dInfo");
const empty = document.getElementById("mini3dEmpty");
const btnFollow = document.getElementById("mini3dFollow");
const btnTop = document.getElementById("mini3dTop");
const btnExpand = document.getElementById("mini3dExpand");

function showEmpty(text) {
  if (!empty) return;
  empty.hidden = !text;
  empty.textContent = text || "";
}

function nedToThree(x, y, z, out) {
  out.set(y, -z, -x);
  return out;
}

// Same height ramp as the 2D map (slam_map.py _STOPS).
const STOPS = [
  [0.4, [63, 182, 168]],
  [2.0, [143, 209, 79]],
  [5.0, [242, 201, 76]],
  [9.0, [242, 153, 74]],
  [14.0, [235, 87, 87]],
];
const GROUND_RGB = [148, 160, 174];
function heightColor(h, out) {
  if (h < STOPS[0][0]) { out[0] = GROUND_RGB[0] / 255; out[1] = GROUND_RGB[1] / 255; out[2] = GROUND_RGB[2] / 255; return; }
  let i = 1;
  while (i < STOPS.length && h > STOPS[i][0]) i++;
  if (i >= STOPS.length) { const c = STOPS[STOPS.length - 1][1]; out[0] = c[0] / 255; out[1] = c[1] / 255; out[2] = c[2] / 255; return; }
  const [h0, c0] = STOPS[i - 1], [h1, c1] = STOPS[i];
  const t = (h - h0) / (h1 - h0);
  for (let k = 0; k < 3; k++) out[k] = (c0[k] + t * (c1[k] - c0[k])) / 255;
}

function cssVar(name, fb) {
  try { return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || fb; } catch (e) { return fb; }
}

function init() {
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, preserveDrawingBuffer: true });
  } catch (e) {
    showEmpty("3D view needs WebGL");
    return;
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 2000);
  camera.position.set(-12, 14, 18);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.maxPolarAngle = Math.PI * 0.495;
  controls.minDistance = 3;
  controls.maxDistance = 400;

  scene.add(new THREE.AmbientLight(0xffffff, 0.75));
  const sun = new THREE.DirectionalLight(0xffffff, 0.9);
  sun.position.set(30, 60, 20);
  scene.add(sun);

  // Ground grid (moved to the estimated ground height once the map is in).
  let grid = null;
  function buildGrid() {
    if (grid) scene.remove(grid);
    const dark = document.documentElement.classList.contains("dark");
    grid = new THREE.GridHelper(400, 80, dark ? 0x334155 : 0xcbd5e1, dark ? 0x1e293b : 0xe2e8f0);
    grid.material.transparent = true;
    grid.material.opacity = 0.6;
    grid.position.y = groundY;
    scene.add(grid);
  }
  let groundY = 0;
  buildGrid();

  // ---- map cloud ----
  const mapGeom = new THREE.BufferGeometry();
  const mapMat = new THREE.PointsMaterial({ size: 0.22, vertexColors: true, sizeAttenuation: true });
  const mapPoints = new THREE.Points(mapGeom, mapMat);
  mapPoints.frustumCulled = false;
  scene.add(mapPoints);
  let mapCount = 0;

  // The 3D view only needs an overview: draw a thinned copy of the cloud. Uploading the full cloud to
  // a GPU that AirSim keeps busy stalled the page's main thread for seconds.
  const MAX_3D_POINTS = 40000;
  async function loadMap() {
    const full = await hub.fetchCloud("cloud");
    if (!full) return;
    const nFull = full.length / 3;
    const stride = Math.max(1, Math.ceil(nFull / MAX_3D_POINTS));
    const n = Math.floor(nFull / stride);
    const pts = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) {
      const j = i * stride * 3;
      pts[3 * i] = full[j]; pts[3 * i + 1] = full[j + 1]; pts[3 * i + 2] = full[j + 2];
    }
    // Ground = low percentile of heights (like the 2D map).
    const ups = new Float32Array(n);
    for (let i = 0; i < n; i++) ups[i] = -pts[3 * i + 2];
    const sorted = ups.slice().sort();
    const ground = n ? sorted[Math.floor(n * 0.02)] : 0;
    const pos = new Float32Array(n * 3);
    const col = new Float32Array(n * 3);
    const c = [0, 0, 0];
    for (let i = 0; i < n; i++) {
      pos[3 * i] = pts[3 * i + 1];
      pos[3 * i + 1] = ups[i];
      pos[3 * i + 2] = -pts[3 * i];
      heightColor(ups[i] - ground, c);
      col[3 * i] = c[0]; col[3 * i + 1] = c[1]; col[3 * i + 2] = c[2];
    }
    mapGeom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    mapGeom.setAttribute("color", new THREE.BufferAttribute(col, 3));
    mapGeom.computeBoundingSphere();
    mapCount = n;
    if (Math.abs(groundY - ground) > 0.05) { groundY = ground; buildGrid(); }
    updateInfo();
  }

  // ---- live scan ----
  const scanGeom = new THREE.BufferGeometry();
  const scanMat = new THREE.PointsMaterial({ size: 0.3, color: new THREE.Color(cssVar("--accent", "#2563eb")), transparent: true, opacity: 0.85 });
  const scanPoints = new THREE.Points(scanGeom, scanMat);
  scanPoints.frustumCulled = false;
  scene.add(scanPoints);
  let scanBusy = false;
  async function loadScan() {
    if (scanBusy) return;
    scanBusy = true;
    try {
      const pts = await hub.fetchCloud("scan");
      if (pts) {
        const n = pts.length / 3;
        const pos = new Float32Array(n * 3);
        for (let i = 0; i < n; i++) {
          pos[3 * i] = pts[3 * i + 1];
          pos[3 * i + 1] = -pts[3 * i + 2];
          pos[3 * i + 2] = -pts[3 * i];
        }
        scanGeom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      }
    } catch (e) {}
    scanBusy = false;
  }

  // ---- flown path (vertex coloured by nav source) ----
  const trailGeom = new THREE.BufferGeometry();
  const trailMat = new THREE.LineBasicMaterial({ vertexColors: true });
  const trailLine = new THREE.LineSegments(trailGeom, trailMat);
  trailLine.frustumCulled = false;
  scene.add(trailLine);
  const cSlam = new THREE.Color(cssVar("--success", "#059669"));
  const cVeh = new THREE.Color(cssVar("--warning", "#d97706"));
  // Drawn as separate segments so jumps between position estimates (> TRAIL_JUMP_M between samples)
  // leave a gap instead of a long straight spike (same rule as the 2D map).
  const TRAIL_JUMP_M = 5.0;
  function setTrail(pts) {
    const pos = new Float32Array(Math.max(0, pts.length - 1) * 6);
    const col = new Float32Array(Math.max(0, pts.length - 1) * 6);
    let k = 0;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      if (Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) > TRAIL_JUMP_M) continue;
      for (const p of [a, b]) {
        pos[3 * k] = p[1]; pos[3 * k + 1] = -p[2]; pos[3 * k + 2] = -p[0];
        const c = b[3] === "slam" ? cSlam : cVeh;
        col[3 * k] = c.r; col[3 * k + 1] = c.g; col[3 * k + 2] = c.b;
        k++;
      }
    }
    trailGeom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    trailGeom.setAttribute("color", new THREE.BufferAttribute(col, 3));
    trailGeom.setDrawRange(0, k);
  }

  // ---- planned path ----
  const planGeom = new THREE.BufferGeometry();
  const planMat = new THREE.LineDashedMaterial({ color: new THREE.Color(cssVar("--accent", "#2563eb")), dashSize: 0.8, gapSize: 0.5 });
  const planLine = new THREE.Line(planGeom, planMat);
  planLine.frustumCulled = false;
  scene.add(planLine);
  let planKey = "";
  function setPlan(plan) {
    const key = plan && plan.pts ? `${plan.pts.length}:${plan.pts[0]}:${plan.pts[plan.pts.length - 1]}` : "";
    if (key === planKey) return;
    planKey = key;
    const pts = plan && plan.pts ? plan.pts : [];
    const pos = new Float32Array(pts.length * 3);
    pts.forEach((p, i) => { pos[3 * i] = p[1]; pos[3 * i + 1] = -p[2]; pos[3 * i + 2] = -p[0]; });
    planGeom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    planGeom.setDrawRange(0, pts.length);
    if (pts.length >= 2) planLine.computeLineDistances();
  }

  // ---- drone model ----
  const drone = new THREE.Group();
  const accent = new THREE.Color(cssVar("--accent", "#2563eb"));
  const bodyMat = new THREE.MeshStandardMaterial({ color: accent, roughness: 0.5, metalness: 0.1 });
  const armMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7 });
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.18, 0.7), bodyMat);
  drone.add(body);
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.16, 0.45, 12), bodyMat);
  nose.rotation.x = -Math.PI / 2; // point along -Z (forward)
  nose.position.z = -0.55;
  drone.add(nose);
  for (const [sx, sz] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.06, 1.0), armMat);
    arm.position.set(sx * 0.32, 0, sz * 0.32);
    arm.rotation.y = sx * sz > 0 ? Math.PI / 4 : -Math.PI / 4;
    drone.add(arm);
    const rotor = new THREE.Mesh(new THREE.TorusGeometry(0.28, 0.03, 6, 24), armMat);
    rotor.rotation.x = Math.PI / 2;
    rotor.position.set(sx * 0.62, 0.08, sz * 0.62);
    drone.add(rotor);
  }
  drone.scale.setScalar(1.6);
  drone.visible = false;
  scene.add(drone);

  // Vertical drop line from the drone to the ground: helps read altitude.
  const dropGeom = new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
  const dropLine = new THREE.Line(dropGeom, new THREE.LineDashedMaterial({ color: 0x94a3b8, dashSize: 0.4, gapSize: 0.3 }));
  dropLine.frustumCulled = false;
  scene.add(dropLine);

  const tmp = new THREE.Vector3();
  const dronePos = new THREE.Vector3();
  let haveDrone = false;
  let follow = true;
  let topView = false;

  hub.on("state", (s) => {
    if (!s.online || !s.nav) {
      showEmpty(s.online === false ? "Waiting for drone telemetry…" : "");
      updateInfo(s);
      return;
    }
    showEmpty(mapCount ? "" : (s.anchored ? "" : "SLAM not anchored yet: showing the flight path only"));
    nedToThree(s.nav.x, s.nav.y, s.nav.z, dronePos);
    if (!haveDrone) {
      haveDrone = true;
      drone.position.copy(dronePos);
      controls.target.copy(dronePos);
      camera.position.copy(dronePos).add(new THREE.Vector3(-10, 10, 14));
    }
    drone.visible = true;
    drone.rotation.y = -((s.nav.yaw_deg || 0) * Math.PI) / 180;
    const arr = dropGeom.attributes.position.array;
    arr[0] = dronePos.x; arr[1] = dronePos.y; arr[2] = dronePos.z;
    arr[3] = dronePos.x; arr[4] = groundY; arr[5] = dronePos.z;
    dropGeom.attributes.position.needsUpdate = true;
    dropLine.computeLineDistances();
    setPlan(s.plan);
    updateInfo(s);
  });
  hub.on("trail", setTrail);
  hub.on("map", loadMap);
  hub.on("scan", loadScan);
  if (hub.trail && hub.trail.length) setTrail(hub.trail);
  if (hub.mapSeq >= 0) loadMap();

  function updateInfo(s) {
    s = s || hub.state || {};
    const parts = [];
    if (mapCount) parts.push(`${(mapCount / 1000).toFixed(mapCount >= 10000 ? 0 : 1)}k pts`);
    if (s.nav) parts.push(`${(-(s.nav.z || 0) - groundY).toFixed(1)} m AGL`);
    info.textContent = parts.length ? parts.join(" · ") : "—";
  }

  // ---- controls ----
  function setFollow(on) {
    follow = on;
    btnFollow.classList.toggle("active", on);
  }
  btnFollow.addEventListener("click", () => setFollow(!follow));
  controls.addEventListener("start", () => { if (topView) { topView = false; btnTop.classList.remove("active"); } });
  btnTop.addEventListener("click", () => {
    topView = !topView;
    btnTop.classList.toggle("active", topView);
    const t = controls.target;
    const dist = camera.position.distanceTo(t);
    if (topView) camera.position.set(t.x, t.y + Math.max(dist, 25), t.z + 0.01);
    else camera.position.set(t.x - 10, t.y + 10, t.z + 14);
  });
  btnExpand.addEventListener("click", () => {
    box.classList.toggle("expanded");
    setTimeout(resize, 260);
  });

  function resize() {
    const w = box.clientWidth, h = box.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(box);
  resize();

  // Theme changes: rebuild the grid colours.
  new MutationObserver(buildGrid).observe(document.documentElement, { attributes: true, attributeFilter: ["class"] });

  // 15 fps is plenty for a 10 Hz telemetry view and keeps the browser's CPU/GPU load low
  // (rendering at the display rate next to the simulator overheated the laptop).
  const FRAME_MS = 1000 / 5;  // 5 fps: shares the GPU with the simulator
  let lastRender = 0;
  function frame() {
    requestAnimationFrame(frame);
    if (box.offsetWidth === 0 || document.hidden) return; // hidden (Geo map view or background tab): skip
    const t = performance.now();
    if (t - lastRender < FRAME_MS) return;
    lastRender = t;
    if (haveDrone) {
      drone.position.lerp(dronePos, 0.35);
      if (follow) {
        // Move camera and target together so the user's chosen angle and distance are kept.
        tmp.copy(drone.position).sub(controls.target).multiplyScalar(0.15);
        controls.target.add(tmp);
        camera.position.add(tmp);
      }
    }
    controls.update();
    renderer.render(scene, camera);
  }
  frame();
}

// ?no3d in the page URL turns the 3D view off (for laptops running the simulator on the same GPU).
const NO_3D = new URLSearchParams(location.search).has("no3d");
if (NO_3D) {
  if (box) box.style.display = "none";
  window.__mini3dDisabled = true;
} else if (!hub || !box || !canvas) {
  console.warn("mini3d: live hub or container missing");
} else {
  init();
}
