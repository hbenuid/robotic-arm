// The Twin, the page's centre: the arm in 3D, posed from the boards' encoders. It only draws: it sends nothing to the
// arm. The model (links, joints, meshes; metres and radians) comes from /api/twin, the meshes from /mesh/<name>, and
// the angles from each motor card's `twin` block in /api/state, which app.js passes on as a "dashboard-state" event.
// Everything loads when the page opens. Each joint is drawn at its URDF angle: arm_settings.json's
// urdf_offset_deg + urdf_direction x its angle on the dashboard, so each joint's 0 draws where the arm stands at it.
// The motion-capture balls glued on the arm (cad/robot/markers.json, in /api/twin's `markers`) ride on their links:
// grey, at their real sizes, named when pointed at, hidden with the "tracker balls" box.
import * as THREE from "/vendor/three/three.module.js";
import { OrbitControls } from "/vendor/three/orbit_controls.js";
import { STLLoader } from "/vendor/three/stl_loader.js";

const TOKEN = document.querySelector('meta[name="dashboard-token"]').content;
const NEAR_DEG = 5;          // this close to a limit: "near"
const AT_DEG = 0.5;          // this close, or past it: "at"
const GHOST_MIN_DEG = 0.2;   // the ghost shows while some target is at least this far from its joint
const COLORS = {             // style.css's palette; the legend's .twin-key swatches match
  live: 0xc9ced8, unref: 0xf5b942, near: 0xf59e5b, at: 0xf87171, off: 0x4a5160, base: 0x8a92a2, jaw: 0x8a92a2,
  ghost: 0x4f8cff, bg: 0x0d0f13, grid: 0x343a47, grid2: 0x1e232c, marker: 0x6f7682,
};
const WORDS = { live: "live", unref: "not referenced", near: "near a limit", at: "at a limit", off: "no reading" };
const CHIP = { live: "ok", unref: "warn", near: "warn", at: "err", off: "" };
const HOME_VIEW = { camera: [0.14, 0.84, 0.46], target: [-0.14, 0, 0.27] };   // the motor side (+Y), as in the photos

const $ = (id) => document.getElementById(id);
const T = { model: null, joints: new Map(), view: null, solid: null, ghost: null, markers: [], st: null, frame: 0 };

// --- the model and its meshes ---------------------------------------------------------------------------------------

async function start() {
  try {
    const res = await fetch("/api/twin", { headers: { "X-Dashboard-Token": TOKEN } });
    if (!res.ok) throw new Error(res.status === 403 ? "the dashboard restarted: reload the page" : `HTTP ${res.status}`);
    const model = await res.json();
    if (!model.ok) throw new Error(model.error);
    const names = [...new Set(model.links.flatMap((l) => l.visuals.map((v) => v.mesh)))];
    const loader = new STLLoader();
    const geometries = new Map();
    let done = 0;
    message(`Loading the arm's meshes: 0 of ${names.length}`);
    await Promise.all(names.map(async (name) => {
      geometries.set(name, await loader.loadAsync(`/mesh/${encodeURIComponent(name)}`));
      message(`Loading the arm's meshes: ${++done} of ${names.length}`);
    }));
    T.model = model;
    for (const j of model.joints) T.joints.set(j.name, j);
    T.view = makeView();
    T.solid = buildArm(model, geometries, false);
    T.ghost = buildArm(model, geometries, true);
    T.view.scene.add(T.solid.root, T.ghost.root);
    T.markers = addMarkers(model, T.solid);
    showMarkers();
    message(null);
    if (T.st) update(T.st);
    redraw();
  } catch (e) {
    message(`No twin: ${e.message}`);
  }
}

function message(text) {
  $("twin-msg").textContent = text || "";
  $("twin-msg").classList.toggle("hidden", !text);
}

function makeView() {
  const box = $("twin-view");
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true });
  } catch (e) {
    throw new Error(`this browser gives the page no WebGL (${e.message})`);
  }
  renderer.setPixelRatio(window.devicePixelRatio);
  box.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(COLORS.bg);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
  camera.up.set(0, 0, 1);   // the URDF's Z is up
  const hemi = new THREE.HemisphereLight(0xffffff, 0x30343c, 1.6);
  hemi.position.set(0, 0, 1);
  const key = new THREE.DirectionalLight(0xffffff, 1.6);
  key.position.set(1.0, -1.2, 2.0);
  const fill = new THREE.DirectionalLight(0xffffff, 0.5);
  fill.position.set(-1.2, 0.8, 0.6);
  const grid = new THREE.GridHelper(1.0, 20, COLORS.grid, COLORS.grid2);   // 1 m in 5 cm squares, on the table
  grid.rotation.x = Math.PI / 2;
  scene.add(hemi, key, fill, grid, new THREE.AxesHelper(0.08));   // x red (forward), y green, z blue

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.addEventListener("change", redraw);
  renderer.domElement.addEventListener("pointermove", hover);
  renderer.domElement.addEventListener("pointerleave", () => $("twin-hover").classList.add("hidden"));
  const view = { box, renderer, scene, camera, controls };
  resetView(view);
  new ResizeObserver(() => resize(view)).observe(box);
  resize(view);
  return view;
}

function resetView(view) {
  view.camera.position.set(...HOME_VIEW.camera);
  view.controls.target.set(...HOME_VIEW.target);
  view.controls.update();
}

function resize(view) {
  const w = view.box.clientWidth, h = view.box.clientHeight;
  if (!w || !h) return;   // not laid out (a narrow window's stacked page before it scrolls in, say)
  view.renderer.setSize(w, h);
  view.camera.aspect = w / h;
  view.camera.updateProjectionMatrix();
  redraw();
}

// One frame when something changed, and on while the orbit's damping settles (its "change" events).
function redraw() {
  if (T.frame || !T.view) return;
  T.frame = requestAnimationFrame(() => {
    T.frame = 0;
    if (!T.view.box.clientWidth) return;   // no size yet: drawn when the resize observer gives it one
    T.view.controls.update();
    T.view.renderer.render(T.view.scene, T.view.camera);
  });
}

// --- the arm --------------------------------------------------------------------------------------------------------

// A URDF origin: rpy turns about the parent's fixed X, Y, Z in that order, R = Rz Ry Rx: three's Euler order "ZYX".
function place(obj, xyz, rpy) {
  obj.position.set(...xyz);
  obj.quaternion.setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], "ZYX"));
}

// The link tree as nested groups: link > joint frame (its origin) > motion (its angle) > child link.
function buildArm(model, geometries, ghost) {
  const visuals = new Map(model.links.map((l) => [l.name, l.visuals]));
  const links = new Map(), motions = new Map();
  const linkGroup = (name) => {
    const group = new THREE.Group();
    const material = ghost
      ? new THREE.MeshBasicMaterial({ color: COLORS.ghost, transparent: true, opacity: 0.16, depthWrite: false })
      : new THREE.MeshStandardMaterial({ color: COLORS.live, metalness: 0.05, roughness: 0.65 });
    for (const v of visuals.get(name) || []) {
      const mesh = new THREE.Mesh(geometries.get(v.mesh), material);
      place(mesh, v.xyz, v.rpy);
      mesh.scale.set(...v.scale);
      group.add(mesh);
    }
    links.set(name, { group, material });
    return group;
  };
  const root = linkGroup(model.root);
  const attach = (parent) => {
    for (const j of model.joints.filter((j) => j.parent === parent)) {
      const frame = new THREE.Group(), motion = new THREE.Group();
      place(frame, j.xyz, j.rpy);
      frame.add(motion);
      motion.add(linkGroup(j.child));
      links.get(parent).group.add(frame);
      motions.set(j.name, { motion, axis: new THREE.Vector3(...j.axis).normalize(), joint: j });
      attach(j.child);
    }
  };
  attach(model.root);
  root.visible = !ghost;
  return { root, links, motions };
}

// --- the tracker balls ----------------------------------------------------------------------------------------------

// Each ball as a grey sphere in its link's group (the link's frame), so it moves with the link; a ball whose link the
// arm lacks is left out (the server names it in `markers_error`).
function addMarkers(model, arm) {
  const material = new THREE.MeshStandardMaterial({ color: COLORS.marker, metalness: 0.1, roughness: 0.45 });
  const balls = [];
  for (const m of model.markers || []) {
    const link = arm.links.get(m.link);
    if (!link) continue;
    const ball = new THREE.Mesh(new THREE.SphereGeometry(m.radius, 24, 16), material);
    ball.position.set(...m.xyz);
    ball.userData = { name: m.name, link: m.link };
    link.group.add(ball);
    balls.push(ball);
  }
  const box = $("twin-markers"), label = $("twin-markers-label");
  box.disabled = balls.length === 0;
  if (model.markers_error) label.title = `${label.title}. ${model.markers_error}`;
  return balls;
}

function showMarkers() {
  for (const ball of T.markers) ball.visible = $("twin-markers").checked;
  $("twin-hover").classList.add("hidden");
  redraw();
}

// The name of the ball under the pointer, beside it; nothing while a button is down (turning or panning the view).
const ray = new THREE.Raycaster();
function hover(e) {
  const tip = $("twin-hover");
  const shown = T.markers.filter((b) => b.visible);
  if (!T.view || e.buttons || !shown.length) {
    tip.classList.add("hidden");
    return;
  }
  const r = T.view.renderer.domElement.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), T.view.camera);
  const hit = ray.intersectObjects(shown, false)[0];
  if (!hit) {
    tip.classList.add("hidden");
    return;
  }
  tip.textContent = `${hit.object.userData.name} · ${hit.object.userData.link}`;
  tip.style.transform = `translate(${e.clientX - r.left + 12}px, ${e.clientY - r.top + 12}px)`;
  tip.classList.remove("hidden");
}

// A joint's value in the URDF's units, from `values` (degrees; mm for a prismatic joint). A mimic follows its leader.
function urdfValue(j, values) {
  if (j.mimic) return j.mimic.multiplier * urdfValue(T.joints.get(j.mimic.joint), values) + j.mimic.offset;
  const v = values[j.name] ?? 0;
  return j.type === "prismatic" ? v / 1000 : THREE.MathUtils.degToRad(v);
}

function pose(arm, values) {
  for (const { motion, axis, joint } of arm.motions.values()) {
    if (joint.type === "fixed") continue;
    const q = urdfValue(joint, values);
    if (joint.type === "prismatic") motion.position.copy(axis).multiplyScalar(q);
    else motion.quaternion.setFromAxisAngle(axis, q);
  }
}

// --- the state ------------------------------------------------------------------------------------------------------

// Each joint the arm has (config.JOINTS, in st.joints): its card's angle, target and limits, what to call it, and how
// its angle maps to the URDF's (settings.py: urdf_offset_deg + urdf_direction x the angle - so the arm's 0 draws as the
// pose it stands in then, homed and at its preset, and its + turns the drawing the way it turns the arm).
function jointStates(st) {
  return st.joints.map(({ name, urdf_offset_deg, urdf_direction }) => {
    const cards = st.motors.filter((m) => m.joint === name);
    const card = cards.find((m) => m.twin && m.twin.deg !== null) || cards[0];
    const t = (card && card.twin) || {};
    const deg = t.deg ?? null;
    let kind = "live";
    if (!card || deg === null || !card.online) kind = "off";
    else if ((t.min_deg !== null && deg <= t.min_deg + AT_DEG) || (t.max_deg !== null && deg >= t.max_deg - AT_DEG)) kind = "at";
    else if ((t.min_deg !== null && deg <= t.min_deg + NEAR_DEG) || (t.max_deg !== null && deg >= t.max_deg - NEAR_DEG)) kind = "near";
    else if (!card.referenced) kind = "unref";
    return { name, card, deg, target: t.target_deg ?? null, min: t.min_deg ?? null, max: t.max_deg ?? null, kind,
             referenced: !!(card && card.referenced), offset: urdf_offset_deg ?? 0, dir: urdf_direction ?? 1 };
  });
}

function update(st) {
  T.st = st;
  if (!T.model) return;
  const joints = jointStates(st);
  const now = {}, goal = {};   // URDF degrees: a joint with no angle stands at its offset (its 0)
  let heading = false;
  for (const j of joints) {
    now[j.name] = j.offset + j.dir * (j.deg ?? 0);
    goal[j.name] = j.offset + j.dir * (j.target ?? j.deg ?? 0);
    if (j.target !== null) heading ||= j.deg === null || Math.abs(j.target - j.deg) >= GHOST_MIN_DEG;
  }
  pose(T.solid, now);
  pose(T.ghost, goal);
  T.ghost.root.visible = heading && $("twin-ghost").checked;
  const kinds = new Map(joints.map((j) => [j.name, j.kind]));
  for (const [name, { material }] of T.solid.links) {
    const parent = T.model.joints.find((j) => j.child === name);
    const kind = parent && kinds.get(parent.name);
    material.color.setHex(kind ? COLORS[kind] : parent ? COLORS.jaw : COLORS.base);
  }
  showJoints(joints);
  showTip(st.twin, joints);
  redraw();
}

const deg = (v) => (v === null ? "—" : `${v.toFixed(1)}°`);
const mm = (p) => `x ${p[0].toFixed(1)}   y ${p[1].toFixed(1)}   z ${p[2].toFixed(1)} mm`;

function showJoints(joints) {
  const body = $("twin-joints").tBodies[0];
  if (body.rows.length !== joints.length) {
    body.replaceChildren(...joints.map(() => {
      const tr = document.createElement("tr");
      tr.innerHTML = '<td class="tj-name"></td><td class="mono tj-deg"></td><td class="mono muted tj-target"></td><td><span class="chip small-chip"></span></td>';
      return tr;
    }));
  }
  joints.forEach((j, i) => {
    const cells = body.rows[i].cells;
    cells[0].textContent = j.name;
    cells[1].textContent = deg(j.deg);
    cells[2].textContent = j.target === null ? "" : `→ ${deg(j.target)}`;
    const chip = cells[3].firstChild;
    chip.className = ["chip", "small-chip", CHIP[j.kind]].filter(Boolean).join(" ");
    chip.textContent = j.kind === "off" ? (j.card ? "no reading" : "no board") : WORDS[j.kind];
    chip.title = j.kind !== "off" && !j.referenced ? "not referenced: the angle counts from where the encoder was at power-on" : "";
  });
}

function showTip(twin, joints) {
  if (!twin) {
    $("twin-tip").textContent = "—";
    $("twin-tip-note").textContent = "No model of the arm on the server.";
    return;
  }
  $("twin-tip").textContent = mm(twin.tip_mm);
  $("twin-target-row").classList.toggle("hidden", !twin.target_tip_mm);
  if (twin.target_tip_mm) $("twin-target-tip").textContent = mm(twin.target_tip_mm);
  const unref = joints.filter((j) => j.kind !== "off" && !j.referenced).map((j) => j.name);
  const off = joints.filter((j) => j.kind === "off").map((j) => j.name);
  const notes = [];
  if (unref.length) notes.push(`${unref.join(", ")} not referenced`);
  if (off.length) notes.push(`${off.join(", ")} at ${off.length > 1 ? "their last reading or 0°" : "its last reading or 0°"}`);
  $("twin-tip-note").textContent = "From the base's bottom face at the base_yaw axis, x forward, z up."
    + (notes.length ? ` Not exact yet: ${notes.join("; ")}.` : "");
}

// --- wiring ---------------------------------------------------------------------------------------------------------

document.addEventListener("dashboard-state", (e) => update(e.detail));
$("twin-ghost").addEventListener("change", () => T.st && update(T.st));
$("twin-markers").addEventListener("change", showMarkers);
$("twin-reset").addEventListener("click", () => T.view && resetView(T.view));
start();   // a module script runs once the page is parsed
