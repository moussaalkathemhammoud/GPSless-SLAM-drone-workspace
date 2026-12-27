/*
 * live_map.js: live data hub + 2D layers on the main SLAM map.
 *
 * Everything here is in the nav frame (local NED metres), the frame the drone flies in. The SLAM
 * map is anchored to it server side (/map/*), so no manual calibration is needed to line up the
 * map, the flown path and the drone.
 *
 * The hub starts on load. The 2D layers start when index.html's window.onload calls
 * window.initLiveMap(ui) with its map objects (they live inside that closure).
 */
(function () {
  "use strict";

  // ------------------------------------------------------------------
  // Live hub: one WebSocket, shared by the 2D map and the 3D mini map.
  // ------------------------------------------------------------------
  const listeners = { state: [], trail: [], map: [], scan: [] };
  const hub = {
    state: null,
    trail: [],          // [[x, y, z, source], ...]
    trailEpoch: -1,
    mapSeq: -1,
    scanSeq: -1,
    connected: false,
    on(ev, fn) { (listeners[ev] = listeners[ev] || []).push(fn); },
    emit(ev, ...a) { (listeners[ev] || []).forEach((fn) => { try { fn(...a); } catch (e) { console.error(e); } }); },
  };
  window.liveHub = hub;

  const API_BASE = (location.protocol === "file:") ? "http://localhost:8000" : "";
  function apiUrl(path) {
    return `${API_BASE}${path}`;
  }

  function wsUrl() {
    if (location.protocol === "file:") return "ws://localhost:8000/map/ws";
    return `${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/map/ws`;
  }

  function handleMessage(msg) {
    hub.state = msg;
    const t = msg.trail;
    if (t) {
      if (t.epoch !== hub.trailEpoch || t.start === 0) {
        hub.trail = t.pts.slice();
        hub.trailEpoch = t.epoch;
      } else if (t.pts.length) {
        hub.trail.length = t.start;
        for (const p of t.pts) hub.trail.push(p);
      }
      hub.emit("trail", hub.trail);
    }
    const m = msg.map || {};
    const anchorKey = msg.anchor ? JSON.stringify([msg.anchor.nav_ref, msg.anchor.rotation_deg, msg.anchor.resets]) : "";
    if (msg.anchored && (m.seq !== hub.mapSeq || anchorKey !== hub._anchorKey) && m.has_map) {
      hub.mapSeq = m.seq;
      hub._anchorKey = anchorKey;
      hub.emit("map", m.seq);
    }
    if (msg.anchored && m.scan_seq !== hub.scanSeq && m.has_scan) {
      hub.scanSeq = m.scan_seq;
      hub.emit("scan", m.scan_seq);
    }
    hub.emit("state", msg);
  }

  let ws = null;
  let pollTimer = null;
  function connect() {
    try {
      ws = new WebSocket(wsUrl());
    } catch (e) {
      startPolling();
      return;
    }
    ws.onopen = () => { hub.connected = true; stopPolling(); };
    ws.onmessage = (ev) => { try { handleMessage(JSON.parse(ev.data)); } catch (e) {} };
    ws.onclose = () => {
      hub.connected = false;
      startPolling();
      setTimeout(connect, 2000);
    };
    ws.onerror = () => { try { ws.close(); } catch (e) {} };
  }
  function startPolling() {
    if (pollTimer) return;
    pollTimer = setInterval(async () => {
      try {
        const r = await fetch(apiUrl("/map/live"));
        const d = await r.json();
        d.trail = { epoch: -2, start: 0, pts: d.trail || [] };
        handleMessage(d);
      } catch (e) {}
    }, 1000);
  }
  function stopPolling() {
    if (pollTimer) clearInterval(pollTimer);
    pollTimer = null;
  }

  // Binary clouds (float32 x, y, z in nav NED).
  hub.fetchCloud = async function (which) {
    const r = await fetch(apiUrl(`/map/${which}.bin?v=${Date.now()}`));
    if (!r.ok) return null;
    return new Float32Array(await r.arrayBuffer());
  };

  connect();

  // ------------------------------------------------------------------
  // 2D layers on the main map
  // ------------------------------------------------------------------
  window.initLiveMap = function (ui) {
  const map = ui.map;
  const SCALE = ui.SCALE;
  const droneMarker = ui.droneMarker;
  const missionLocked = () => { try { return !!ui.isMissionLocked(); } catch (e) { return false; } };

  const css = (name, fb) => {
    try { return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || fb; } catch (e) { return fb; }
  };
  const ll = (x, y) => ui.toLatLng(x, y);
  const canvasRenderer = L.canvas({ padding: 0.3 });

  map.createPane("slamHeight");
  map.getPane("slamHeight").style.zIndex = 250;
  map.createPane("slamLive");
  map.getPane("slamLive").style.zIndex = 450;

  const layers = {
    height: L.layerGroup().addTo(map),
    trail: L.layerGroup().addTo(map),
    plan: L.layerGroup().addTo(map),
    // Off by default: redrawing hundreds of markers per scan is costly next to the simulator.
    scan: L.layerGroup(),
    ghosts: L.layerGroup().addTo(map),
  };

  let heightOverlay = null;
  const trailSlam = L.polyline([], { color: css("--success", "#059669"), weight: 3, opacity: 0.9, renderer: canvasRenderer, pane: "slamLive" }).addTo(layers.trail);
  const trailVeh = L.polyline([], { color: css("--warning", "#d97706"), weight: 3, opacity: 0.9, renderer: canvasRenderer, pane: "slamLive" }).addTo(layers.trail);
  const planDone = L.polyline([], { color: css("--accent", "#2563eb"), weight: 2, opacity: 0.35, dashArray: "4 6", renderer: canvasRenderer, pane: "slamLive" }).addTo(layers.plan);
  const planTodo = L.polyline([], { color: css("--accent", "#2563eb"), weight: 3, opacity: 0.9, dashArray: "8 6", renderer: canvasRenderer, pane: "slamLive" }).addTo(layers.plan);
  const planEnd = L.circleMarker([0, 0], { radius: 6, color: css("--accent", "#2563eb"), weight: 2, fillOpacity: 0.15, pane: "slamLive" });
  const carrot = L.circleMarker([0, 0], { radius: 4, color: css("--accent", "#2563eb"), weight: 2, fillColor: "#fff", fillOpacity: 1, pane: "slamLive" });
  const truthMarker = L.circleMarker([0, 0], { radius: 7, color: "#64748b", weight: 2, dashArray: "3 3", fill: false, pane: "slamLive" });
  const vehMarker = L.circleMarker([0, 0], { radius: 3, color: css("--warning", "#d97706"), weight: 0, fillOpacity: 0.9, pane: "slamLive" });
  let scanDots = [];

  // Drone: heading arrow instead of the emoji.
  const droneArrow = L.divIcon({
    className: "drone-arrow",
    iconSize: [34, 34],
    iconAnchor: [17, 17],
    html: '<div class="drone-arrow-rot"><svg viewBox="0 0 34 34"><circle cx="17" cy="17" r="15" class="halo"/><path d="M17 5 L25 26 L17 21 L9 26 Z" class="body"/></svg></div>',
  });

  function screenAngleDeg(x, y, yawDeg) {
    // Heading (NED, 0 = north) -> clockwise screen angle from "up", for the current axis mode.
    const a = (yawDeg * Math.PI) / 180;
    const p0 = ll(x, y);
    const p1 = ll(x + Math.cos(a), y + Math.sin(a));
    return (Math.atan2(p1[1] - p0[1], p1[0] - p0[0]) * 180) / Math.PI;
  }

  let liveActive = false;
  let followDrone = false;
  let lastPannedAt = 0;

  function setActive(on) {
    if (on === liveActive) return;
    liveActive = on;
    window.__liveMapActive = on;
    try { droneMarker.setIcon(on ? droneArrow : L.divIcon({ html: "🚁", iconSize: [30, 30], className: "" })); } catch (e) {}
  }

  hub.on("state", (s) => {
    if (!s.online || !s.nav) { setActive(false); return; }
    setActive(true);
    const nav = s.nav;
    const pos = ll(nav.x, nav.y);
    if (!missionLocked()) {
      droneMarker.setLatLng(pos);
    }
    const el = droneMarker.getElement && droneMarker.getElement();
    if (el) {
      const rot = el.querySelector(".drone-arrow-rot");
      if (rot) rot.style.transform = `rotate(${screenAngleDeg(nav.x, nav.y, nav.yaw_deg || 0)}deg)`;
      el.classList.toggle("on-slam", nav.source === "slam");
    }

    // Ghosts: flight-controller estimate and simulator ground truth.
    if (s.truth) { truthMarker.setLatLng(ll(s.truth.x, s.truth.y)); if (!layers.ghosts.hasLayer(truthMarker)) layers.ghosts.addLayer(truthMarker); }
    else layers.ghosts.removeLayer(truthMarker);
    if (s.vehicle && nav.source === "slam") { vehMarker.setLatLng(ll(s.vehicle.x, s.vehicle.y)); if (!layers.ghosts.hasLayer(vehMarker)) layers.ghosts.addLayer(vehMarker); }
    else layers.ghosts.removeLayer(vehMarker);

    // Plan + carrot.
    const plan = s.plan;
    if (plan && plan.pts && plan.pts.length >= 2) {
      const done = [], todo = [];
      let acc = 0;
      const sProg = Number(plan.s || 0);
      for (let i = 0; i < plan.pts.length; i++) {
        const p = plan.pts[i];
        if (i > 0) { const q = plan.pts[i - 1]; acc += Math.hypot(p[0] - q[0], p[1] - q[1]); }
        if (acc <= sProg) done.push(ll(p[0], p[1]));
        if (acc >= sProg - 1e-6 || i === plan.pts.length - 1) todo.push(ll(p[0], p[1]));
      }
      if (done.length && todo.length) todo.unshift(done[done.length - 1]);
      planDone.setLatLngs(done);
      planTodo.setLatLngs(todo);
      const end = plan.pts[plan.pts.length - 1];
      planEnd.setLatLng(ll(end[0], end[1]));
      if (!layers.plan.hasLayer(planEnd)) layers.plan.addLayer(planEnd);
      if (plan.carrot) { carrot.setLatLng(ll(plan.carrot[0], plan.carrot[1])); if (!layers.plan.hasLayer(carrot)) layers.plan.addLayer(carrot); }
    } else {
      planDone.setLatLngs([]); planTodo.setLatLngs([]);
      layers.plan.removeLayer(planEnd); layers.plan.removeLayer(carrot);
    }

    // Keep the drone in view (after the first zoom to the map, so the two don't fight).
    fitToMapOnce();
    const now = Date.now();
    if (!zoomedToMap && s.map && s.map.has_map && !userMoved) { updateHud(s); return; }
    if (followDrone && now - lastPannedAt > 250) {
      lastPannedAt = now;
      map.panTo(pos, { animate: true, duration: 0.25 });
    } else if (!followDrone && !missionLocked() && !map.getBounds().pad(-0.1).contains(pos) && now - lastPannedAt > 1000) {
      lastPannedAt = now;
      map.panTo(pos, { animate: true, duration: 0.4 });
    }
    updateHud(s);
  });

  hub.on("trail", (pts) => {
    // Split into runs by nav source: green while steering on SLAM, amber on the fallback.
    // A gap of more than TRAIL_JUMP_M between consecutive samples (5 Hz, <= ~2 m/s) is a jump between
    // position estimates (SLAM <-> flight controller, re-anchoring), not a flight: break the line there
    // instead of drawing a long straight spike.
    const TRAIL_JUMP_M = 5.0;
    const runs = [];
    let prev = null;
    for (const p of pts) {
      const src = p[3] === "slam" ? "slam" : "veh";
      const q = ll(p[0], p[1]);
      const jump = prev !== null && Math.hypot(p[0] - prev[0], p[1] - prev[1]) > TRAIL_JUMP_M;
      const last = runs[runs.length - 1];
      if (!last || jump) {
        runs.push({ src, pts: [q] });
      } else if (last.src !== src) {
        // Start the new run at the previous run's last point so the path has no gap.
        runs.push({ src, pts: [last.pts[last.pts.length - 1], q] });
      } else {
        last.pts.push(q);
      }
      prev = p;
    }
    trailSlam.setLatLngs(runs.filter((r) => r.src === "slam").map((r) => r.pts));
    trailVeh.setLatLngs(runs.filter((r) => r.src === "veh").map((r) => r.pts));
  });

  // Height map raster.
  let heightReq = 0;
  let zoomedToMap = false;
  let lastMapBounds = null;
  function fitToMapOnce() {
    if (zoomedToMap || userMoved || !lastMapBounds || missionLocked()) return;
    const size = map.getSize();
    if (!size.x || !size.y || map._animatingZoom) return; // an animation in flight would undo the fit
    map.fitBounds(lastMapBounds, { padding: [40, 40], maxZoom: 1, animate: false });
    zoomedToMap = true;
  }
  let userMoved = false;
  // Only auto-zoom to the map if the user hasn't started looking around themselves.
  ["mousedown", "wheel", "touchstart"].forEach((ev) =>
    map.getContainer().addEventListener(ev, () => { userMoved = true; }, { passive: true, once: true }));
  async function refreshHeightMap() {
    const id = ++heightReq;
    try {
      const q = `axes=${encodeURIComponent(ui.getAxisMode())}&res=0.2`;
      const r = await fetch(apiUrl(`/map/2d/meta?${q}`));
      if (!r.ok) return;
      const meta = await r.json();
      if (id !== heightReq) return;
      const b = meta.bounds;
      const bounds = [[b[0][0] * SCALE, b[0][1] * SCALE], [b[1][0] * SCALE, b[1][1] * SCALE]];
      const url = apiUrl(`/map/2d.png?${q}&v=${meta.map_seq}-${Date.now()}`);
      // Preload so the old image stays until the new one is ready (no flicker).
      const img = new Image();
      img.onload = () => {
        if (id !== heightReq) return;
        if (!heightOverlay) {
          heightOverlay = L.imageOverlay(url, bounds, { pane: "slamHeight", opacity: 0.92, className: "height-map" }).addTo(layers.height);
        } else {
          heightOverlay.setUrl(url);
          heightOverlay.setBounds(L.latLngBounds(bounds));
        }
        legendMax.textContent = `${Math.max(2, Math.ceil(meta.max_height_m || 0))} m`;
        lastMapBounds = bounds;
        fitToMapOnce();
      };
      img.src = url;
    } catch (e) {}
  }
  hub.on("map", refreshHeightMap);
  // Re-render when the display axes change.
  try {
    const sel = document.getElementById("axisMode");
    if (sel) sel.addEventListener("change", () => { refreshHeightMap(); hub.emit("trail", hub.trail); });
  } catch (e) {}

  // Latest lidar scan as faint dots (decimated).
  let scanBusy = false;
  let lastScanDraw = 0;
  hub.on("scan", async () => {
    if (Date.now() - lastScanDraw < 2000) return;  // at most every 2 s
    lastScanDraw = Date.now();
    if (scanBusy || !map.hasLayer(layers.scan)) return;
    scanBusy = true;
    try {
      const pts = await hub.fetchCloud("scan");
      layers.scan.clearLayers();
      scanDots = [];
      if (pts) {
        const n = pts.length / 3;
        const step = Math.max(1, Math.floor(n / 300));
        const color = css("--accent", "#2563eb");
        for (let i = 0; i < n; i += step) {
          scanDots.push(L.circleMarker(ll(pts[3 * i], pts[3 * i + 1]), {
            radius: 1.2, weight: 0, fillColor: color, fillOpacity: 0.35, renderer: canvasRenderer, interactive: false, pane: "slamLive",
          }).addTo(layers.scan));
        }
      }
    } catch (e) {}
    scanBusy = false;
  });

  // ------------------------------------------------------------------
  // Map controls: layers + follow, legend
  // ------------------------------------------------------------------
  const LayersCtl = L.Control.extend({
    options: { position: "topright" },
    onAdd() {
      const el = L.DomUtil.create("div", "map-card layers-card");
      el.innerHTML = `
        <div class="map-card-title">Layers</div>
        <label><input type="checkbox" data-layer="height" checked> Height map</label>
        <label><input type="checkbox" data-layer="trail" checked> Flown path</label>
        <label><input type="checkbox" data-layer="plan" checked> Planned path</label>
        <label><input type="checkbox" data-layer="scan"> Live scan</label>
        <label><input type="checkbox" data-layer="ghosts" checked> Truth / FC pose</label>
        <div class="map-card-sep"></div>
        <label><input type="checkbox" data-follow> Follow drone</label>`;
      L.DomEvent.disableClickPropagation(el);
      L.DomEvent.disableScrollPropagation(el);
      el.querySelectorAll("input[data-layer]").forEach((cb) => {
        cb.addEventListener("change", () => {
          const g = layers[cb.dataset.layer];
          if (cb.checked) g.addTo(map); else map.removeLayer(g);
        });
      });
      el.querySelector("input[data-follow]").addEventListener("change", (e) => { followDrone = e.target.checked; });
      return el;
    },
  });
  new LayersCtl().addTo(map);

  let legendMax;
  const LegendCtl = L.Control.extend({
    options: { position: "bottomright" },
    onAdd() {
      const el = L.DomUtil.create("div", "map-card legend-card");
      el.innerHTML = `
        <div class="legend-row"><span class="legend-title">Height</span><span class="legend-bar"></span><span class="legend-max">14 m</span></div>
        <div class="legend-row">
          <span class="legend-key"><i class="sw ground"></i>Ground</span>
          <span class="legend-key"><i class="ln slam"></i>SLAM</span>
          <span class="legend-key"><i class="ln fallback"></i>Fallback</span>
          <span class="legend-key"><i class="ln plan"></i>Plan</span>
        </div>
        <div class="legend-row hud" id="mapHud">waiting for drone…</div>`;
      legendMax = el.querySelector(".legend-max");
      L.DomEvent.disableClickPropagation(el);
      return el;
    },
  });
  new LegendCtl().addTo(map);

  function updateHud(s) {
    const el = document.getElementById("mapHud");
    if (!el) return;
    const parts = [];
    parts.push(s.anchored ? "SLAM anchored" : "SLAM not anchored");
    if (s.nav) parts.push(`${s.speed != null ? s.speed.toFixed(1) : "–"} m/s`);
    if (s.plan && s.plan.length) parts.push(`${Math.max(0, s.plan.length - (s.plan.s || 0)).toFixed(0)} m to go`);
    el.textContent = parts.join(" · ");
  }

  // Catch up with whatever the hub already received.
  if (hub.state) hub.emit("state", hub.state);
  if (hub.trail.length) hub.emit("trail", hub.trail);
  if (hub.mapSeq >= 0) refreshHeightMap();
  };
})();
