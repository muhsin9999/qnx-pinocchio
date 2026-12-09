// app.js - the 3D viewer for pin-arm.
//
// Live: served by pin-arm on QNX, it reads the /events stream (30 updates a
// second: joint angles, timing, errors) and sends button presses to /api/....
// Replay: if there is no live stream (e.g. on the public website), it plays
// recording.json, a capture of the same stream made from a real QNX run.
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";

const URDF = "models/example-robot-data/robots/panda_description/urdf/panda.urdf";
const JOINTS = ["panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4", "panda_joint5",
                "panda_joint6", "panda_joint7", "panda_finger_joint1", "panda_finger_joint2"];
const STOP_LIMIT_MS = 5;
// Where pin-arm is: the same machine that served this page, or ?qnx=http://host:port
// (e.g. a copy of this page on another server, talking to a QNX VM on this PC).
const QNX = (new URLSearchParams(location.search).get("qnx") || "").replace(/\/$/, "");
const at = (path) => (QNX ? QNX + "/" : "") + path;
// The public copy of this page (e.g. on Vercel) has no robot behind it: go
// straight to the recording instead of asking for a live stream first.
const PUBLIC = !QNX && !/^(localhost|127\.|192\.168\.|10\.)/.test(location.hostname);
const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------- 3D scene
const canvas = $("scene");
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(35, 1, 0.05, 20);
camera.position.set(1.55, 0.95, 1.35);
const controls = new OrbitControls(camera, canvas);
controls.target.set(0.25, 0.35, 0);
controls.enableDamping = true;
controls.minDistance = 0.8;
controls.maxDistance = 4;
controls.maxPolarAngle = Math.PI * 0.49;

scene.add(new THREE.HemisphereLight(0xffffff, 0x8a857a, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(1.5, 3, 1.2);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1, near: 0.5, far: 6 });
scene.add(sun);

const floor = new THREE.Mesh(new THREE.CircleGeometry(1.6, 64), new THREE.ShadowMaterial({ opacity: 0.18 }));
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.PolarGridHelper(1.4, 12, 7, 64, 0x9c988c, 0xc9c6bc);
grid.material.transparent = true;
grid.material.opacity = 0.5;
scene.add(grid);

// The robot's own frame is Z-up; three.js is Y-up. Everything in robot
// coordinates goes into `world`.
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);

const ORANGE = 0xf2541b;
function trail(color, opacity, n = 240) {  // the last n points of a moving point
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(n * 3), 3));
  geo.setDrawRange(0, 0);
  const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
  line.frustumCulled = false;
  world.add(line);
  let count = 0;
  return {
    push(p) {
      const a = geo.attributes.position.array;
      if (count < n) count++; else a.copyWithin(0, 3);
      a.set(p, (count - 1) * 3);
      geo.attributes.position.needsUpdate = true;
      geo.setDrawRange(0, count);
    },
  };
}
const targetTrail = trail(ORANGE, 0.9);
const gripTrail = trail(0x17191b, 0.35);
const targetDot = new THREE.Mesh(new THREE.SphereGeometry(0.012, 20, 12), new THREE.MeshBasicMaterial({ color: ORANGE }));
world.add(targetDot);

// The meshes arrive after the URDF itself, so the ghost (a see-through copy
// showing where the controller wants the arm) is made once everything has loaded.
let arm = null, ghost = null;
const manager = new THREE.LoadingManager();
const loader = new URDFLoader(manager);
loader.packages = { "example-robot-data": "models/example-robot-data" };
loader.load(URDF, (robot) => { arm = robot; });
manager.onLoad = () => {
  if (!arm || ghost) return;
  arm.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  ghost = arm.clone();
  // Pushed slightly back in depth: hidden where it overlaps the arm, visible where they differ.
  const glass = new THREE.MeshBasicMaterial({ color: ORANGE, transparent: true, opacity: 0.25, depthWrite: false,
                                              polygonOffset: true, polygonOffsetFactor: 4, polygonOffsetUnits: 4 });
  ghost.traverse((o) => { if (o.isMesh) { o.castShadow = false; o.material = glass; } });
  world.add(arm, ghost);
  if (latest) apply(latest);
};

function resize() {
  const r = canvas.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / r.height;
  // On wide screens, draw the arm right of centre so it clears the title.
  if (r.width > 900) camera.setViewOffset(r.width, r.height, -r.width * 0.2, 0, r.width, r.height);
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
}
addEventListener("resize", resize);
resize();
(function frame() {
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
})();

// ---------------------------------------------------------------- the panel
const chart = $("chart");
const lateWindow = [];  // [stale, steps] per update, last 10 s (robot time)
const history = [];  // oldest the robot's newest command got (ms) per update, last 10 s
function drawChart() {
  const dpr = devicePixelRatio || 1, w = chart.clientWidth, h = chart.clientHeight;
  if (chart.width !== w * dpr) { chart.width = w * dpr; chart.height = h * dpr; }
  const g = chart.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const css = getComputedStyle(document.documentElement);
  const ink = css.getPropertyValue("--ink-2").trim(), orange = css.getPropertyValue("--orange").trim();
  const top = 20, y = (ms) => h - 6 - (Math.min(ms, top) / top) * (h - 14);  // 0..20 ms
  const n = 300, bw = w / n;
  history.forEach((ms, i) => {
    g.fillStyle = ms > STOP_LIMIT_MS ? orange : css.getPropertyValue("--ink").trim();
    const x = w - (history.length - i) * bw;
    g.fillRect(x, y(ms), Math.max(bw - 0.4, 0.6), h - 6 - y(ms));
  });
  // Reference lines and their labels on top of the bars.
  g.font = "500 10px Martian Mono, monospace";
  const paper = css.getPropertyValue("--paper").trim();
  for (const [ms, label, col] of [[1, "1 ms: on time", ink], [STOP_LIMIT_MS, "5 ms: brakes", orange], [top, "20 ms", ink]]) {
    g.strokeStyle = col; g.setLineDash([3, 3]); g.lineWidth = 1;
    if (ms < top) { g.beginPath(); g.moveTo(0, y(ms)); g.lineTo(w, y(ms)); g.stroke(); }
    const tw = g.measureText(label).width, ly = ms < top ? y(ms) - 3 : 14;
    g.fillStyle = paper; g.fillRect(3, ly - 10, tw + 6, 13);
    g.fillStyle = col; g.fillText(label, 6, ly);
  }
  g.setLineDash([]);
}

function setText(id, v) { const e = $(id); if (e.textContent !== v) e.textContent = v; }
let latest = null, mode = "live";

function apply(s) {
  latest = s;
  if (ghost) {
    let apart = 0;
    JOINTS.forEach((j, i) => {
      arm.setJointValue(j, s.q[i]);
      ghost.setJointValue(j, s.qd[i]);
      apart = Math.max(apart, Math.abs(s.q[i] - s.qd[i]));
    });
    ghost.visible = apart > 0.015;  // only when it's visibly somewhere else
  }
  targetDot.position.set(...s.target);
  if (!s.stopped) { targetTrail.push(s.target); gripTrail.push(s.grip); }

  setText("avg", s.avg_us ? (s.avg_us / 1000).toFixed(3) : "–");
  setText("max", (s.age_us / 1000).toFixed(2));
  lateWindow.push([s.stale, s.ticks]);
  if (lateWindow.length > 300) lateWindow.shift();
  const [late, cycles] = lateWindow.reduce((a, b) => [a[0] + b[0], a[1] + b[1]], [0, 0]);
  setText("late", cycles ? ((100 * late) / cycles).toFixed(1) : "–");
  setText("err", s.stopped ? "–" : s.err_mm.toFixed(1));
  $("max").parentElement.classList.toggle("bad", s.age_us / 1000 > STOP_LIMIT_MS);
  $("late").parentElement.classList.toggle("bad", cycles && late / cycles > 0.05);
  setText("stops", String(s.stops));
  history.push(s.age_us / 1000);
  if (history.length > 300) history.shift();
  drawChart();

  $("mode-rt").setAttribute("aria-checked", s.mode === "rt");
  $("mode-naive").setAttribute("aria-checked", s.mode === "naive");
  $("load").setAttribute("aria-pressed", s.load);
  setText("load-label", s.load ? "Busy" : "Idle");
  $("reset").disabled = !s.stopped || mode !== "live";

  const b = $("banner");
  let state = "ok", title = "In control", text = "The gripper is tracing its figure-eight.";
  if (s.stopped) {
    state = "stop"; title = "Safety stop";
    text = `No torque command for over ${STOP_LIMIT_MS} ms, so the robot put its brakes on. ` +
           (s.mode === "naive" ? "The ordinary controller was waiting behind the busy software." : "");
  } else if (s.age_us / 1000 > 2.5) {
    state = "warn"; title = "Running late";
    text = "Commands are arriving late; the robot is close to stopping.";
  }
  if (b.dataset.state !== state) b.dataset.state = state;
  setText("banner-title", title);
  setText("banner-text", text);
}

// ---------------------------------------------------------------- live or replay
function setSource(kind, label) {
  mode = kind;
  $("srcdot").className = "dot " + kind;
  setText("source", label);
  document.querySelectorAll(".seg button, #load").forEach((e) => {
    e.disabled = kind !== "live";
    e.title = kind === "live" ? "" : "This is a recording: the controls work when the page is connected to QNX.";
  });
  $("replay-note").hidden = kind !== "replay";
}

const api = (path) => fetch(at("api/" + path)).catch(() => {});
$("mode-rt").onclick = () => api("mode?rt");
$("mode-naive").onclick = () => api("mode?naive");
$("load").onclick = () => api($("load").getAttribute("aria-pressed") === "true" ? "load?off" : "load?on");
$("reset").onclick = () => api("reset");

let gotLive = false;
if (PUBLIC) startReplay();
else {
  const es = new EventSource(at("events"));
  es.addEventListener("state", (ev) => {
    if (!gotLive) { gotLive = true; setSource("live", "Live from QNX 8.0"); }
    apply(JSON.parse(ev.data));
  });
  setTimeout(() => { if (!gotLive) { es.close(); startReplay(); } }, 2500);
}

async function startReplay() {
  let rec;
  try { rec = await (await fetch("recording.json")).json(); } catch { setSource("", "No live robot and no recording"); return; }
  setSource("replay", `Replay of a QNX 8.0 run · ${rec.recorded || ""}`);
  const frames = rec.frames, caps = rec.captions || [], cap = $("caption");
  const t0 = frames[0].t;
  let i = 0, start = performance.now();
  (function tick() {
    const t = t0 + (performance.now() - start) / 1000;
    if (t > frames[frames.length - 1].t) { start = performance.now(); i = 0; }
    while (i < frames.length - 1 && frames[i + 1].t <= t) apply(frames[++i]);
    const c = caps.filter((c) => c.t <= t - t0).pop();
    cap.hidden = !c;
    if (c && cap.textContent !== c.text) cap.textContent = c.text;
    setTimeout(tick, 15);
  })();
}
