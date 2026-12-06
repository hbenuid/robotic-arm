// The motor dashboard's page. It polls /api/state every 100 ms and sends every action to /api/cmd. The server
// (bench.py) checks every move and owns every safety rule: nothing here is trusted to keep the motor safe.
"use strict";

const TOKEN = document.querySelector('meta[name="dashboard-token"]').content;
const $ = (id) => document.getElementById(id);
const $$ = (sel) => Array.from(document.querySelectorAll(sel));
const HEADERS = { "Content-Type": "application/json", "X-Dashboard-Token": TOKEN };
const MOVING = new Set([2, 3, 4, 5, 6]);
const TESTS = {
  repeat: "Back and forth between A and B: the error at each end, stalls.",
  step: "One step from where it is: rise, overshoot, settling.",
  sweep: "End to end at each speed: measured speed, current, angle error.",
  firmware: "Firmware, work mode and settings. Nothing moves.",
  direction: "A small step; you say which way it turned. That gives the sign.",
  switch: "Slowly through the home switch and back: where it turns on and off.",
};

const S = {
  st: null, samples: [], sampleSeq: 0, logSeq: 0, noticeSeq: 0,
  logPaused: false, graphPaused: false, graphSpan: 30, speedSrc: "encoder", showCmd: true, pidLoop: "vfoc",
  context: null, jogs: {}, activeKey: null, cards: {}, sensorRows: {}, armed: null,   // jogs: motor key -> its running jog (jogStart)
  routineKey: null, routineTable: null, questionKey: null, findings: null, filled: false, armKey: null,
};

// --- server ---------------------------------------------------------------------------------------------------------

async function api(action, body = {}) {
  try {
    const res = await fetch("/api/cmd", { method: "POST", headers: HEADERS, body: JSON.stringify({ action, ...body }) });
    if (res.status === 403) return { ok: false, error: "The dashboard restarted: reload the page" };
    return await res.json();
  } catch (e) {
    return { ok: false, error: `no answer from the dashboard (${e.message})` };
  }
}

function say(el, text, ok) {
  if (!el) return;
  el.textContent = text || "";
  el.classList.toggle("err", ok === false);
  el.classList.toggle("ok", ok === true);
}

async function act(action, body, el, okText) {
  const r = await api(action, body);
  say(el, r.ok ? (r.message || okText || "done") : r.error, r.ok);
  return r;
}

function toast(text, level = "info") {
  const el = document.createElement("div");
  el.className = `toast ${level}`;
  el.textContent = text;
  $("toasts").prepend(el);
  setTimeout(() => el.remove(), level === "info" ? 5000 : 10000);
  while ($("toasts").children.length > 5) $("toasts").lastChild.remove();
}

async function download(path, name) {
  const res = await fetch(path, { headers: { "X-Dashboard-Token": TOKEN } });
  if (!res.ok) { toast(await res.text(), "err"); return; }
  const a = document.createElement("a");
  a.href = URL.createObjectURL(await res.blob());
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

const stamp = () => new Date().toISOString().replace(/[:T]/g, "-").slice(0, 19);

async function poll() {
  try {
    const res = await fetch(`/api/state?samples=${S.sampleSeq}&log=${S.logSeq}&notices=${S.noticeSeq}&active=${S.activeKey ?? ""}`,
      { headers: { "X-Dashboard-Token": TOKEN } });
    if (res.status === 403) throw new Error("the dashboard restarted: reload the page");
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const st = await res.json();
    if (st.active !== S.activeKey) {   // another motor is active: its samples came from the start; its panels refill
      S.activeKey = st.active;
      S.samples = [];
      S.sampleSeq = 0;
      S.context = null;
      S.routineKey = S.routineTable = S.questionKey = S.findings = null;
    }
    ingest(st);
    render(st);
    document.dispatchEvent(new CustomEvent("dashboard-state", { detail: st }));   // the Twin (twin.js)
  } catch (e) {
    $("conn").textContent = `no answer: ${e.message}`;
    $("online-dot").classList.remove("on");
    jogStop(false);
  }
  setTimeout(poll, 100);
}

function ingest(st) {
  if (st.samples.length) {
    S.samples.push(...st.samples);
    S.sampleSeq = st.samples[st.samples.length - 1][0];
    const cutoff = S.samples[S.samples.length - 1][1] - 600;
    let drop = 0;
    while (drop < S.samples.length && (S.samples[drop][1] < cutoff || S.samples.length - drop > 60000)) drop++;
    if (drop) S.samples.splice(0, drop);
  }
  if (st.log.length) {
    S.logSeq = st.log[st.log.length - 1].seq;
    if (!S.logPaused) addLog(st.log);
  }
  for (const n of st.notices) {
    S.noticeSeq = Math.max(S.noticeSeq, n.seq);
    if (S.st) toast(n.text, n.level);   // not the ones from before this page loaded
  }
}

// --- units ----------------------------------------------------------------------------------------------------------

function units(st) {
  const g = st.gear_ratio, cpd = st.counts_per_joint_deg, sign = st.sign;
  if (st.mode === "bench") return { pos: (c) => (c * 360) / 16384, spd: (r) => r, posUnit: "° motor", spdUnit: "RPM", rel: false };
  if (st.zero_deg === null) return { pos: (c) => (sign * c) / cpd, spd: (r) => r * 6 * g, posUnit: "° from encoder zero", spdUnit: "°/s", rel: true };
  return { pos: (c) => st.zero_deg + (sign * c) / cpd, spd: (r) => r * 6 * g, posUnit: "°", spdUnit: "°/s", rel: false };
}

const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? "—" : Number(v).toFixed(d));
// A motor whose last move came to rest off its target: its moves wait for Set zero. A server started before a pull
// that the page came with sends no off_target: on target, not every Home button greyed out over "lands —° off".
const offTarget = (m) => !!m && m.off_target !== null && m.off_target !== undefined;
const num = (id) => parseFloat($(id).value);
const int = (id) => parseInt($(id).value, 10);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const round = (v, d = 1) => Math.round(v * 10 ** d) / 10 ** d;
const active = (r) => r && ["running", "waiting"].includes(r.status);

// The home switch (the joint's KY-003 on IN_1): what it means, and the level the board reads. It pulls IN_1 low while
// it sees the magnet.
function homeWords(on) {
  return on ? ["magnet", "IN_1 low"] : ["clear", "IN_1 high"];
}

function chip(id, text, cls = "") {
  const el = $(id);
  const small = el.classList.contains("small-chip");
  el.textContent = text;
  el.className = ["chip", cls, small ? "small-chip" : ""].filter(Boolean).join(" ");
}

// --- render ---------------------------------------------------------------------------------------------------------

function render(st) {
  const first = !S.st;
  S.st = st;
  const u = units(st), r = st.readout, fresh = r.fresh || {};
  const joint = st.joints.find((j) => j.name === st.joint);
  const joint_mode = st.mode === "joint", noRef = joint_mode && st.zero_deg === null;
  const testing = active(st.routine);

  if (first) {
    $("joint-select").innerHTML = st.joints.map((j) => `<option value="${j.name}">${j.name}</option>`).join("");
    $("set-82").innerHTML = Object.entries(st.work_modes).map(([k, v]) => `<option value="${k}">${k} ${v}</option>`).join("");
    $("set-82").value = "5";
    $("pf-curve").innerHTML = st.curves.map((c) => `<option value="${c}">${c}</option>`).join("");
    $("set-9B").innerHTML = Array.from({ length: 9 }, (_, i) => `<option value="${i}">${(i + 1) * 10} %</option>`).join("");
    $("set-9B").value = "4";
    $("add-joint").innerHTML = st.joints.map((j) => `<option value="${j.name}">${j.name}</option>`).join("");
    const free = st.joints.find((j) => !st.motors.some((m) => m.joint === j.name)) || st.joints[0];
    $("add-joint").value = free.name;
    $("add-id").value = free.can_id ?? "";
    showTest($("test-kind").value);
  }
  const key = `${st.mode}|${st.joint}|${st.can_id}|${st.zero_deg === null}|${st.sign}`;
  if (key !== S.context) { S.context = key; fillDefaults(st, u); }

  // identity, mode
  $("board-name").textContent = `${st.joint} · id ${st.can_id}`;
  $("conn").textContent = st.bus_error ? `bus error: ${st.bus_error}` : `${st.online ? "online" : "OFFLINE"} · ${st.label}`;
  $("conn").classList.toggle("err", !!st.bus_error);
  $("online-dot").classList.toggle("on", st.online);
  $("mode-joint").classList.toggle("on", joint_mode);
  $("mode-bench").classList.toggle("on", !joint_mode);
  $$(".joint-only").forEach((el) => el.classList.toggle("hidden", !joint_mode));
  $$(".bench-only").forEach((el) => el.classList.toggle("hidden", joint_mode));
  $("bench-banner").classList.toggle("hidden", joint_mode);
  $$(".unit-pos").forEach((el) => (el.textContent = joint_mode ? "°" : "° motor"));
  $$(".unit-speed").forEach((el) => (el.textContent = joint_mode ? "°/s" : "RPM"));
  $$(".unit-pos-text").forEach((el) => (el.textContent = joint_mode ? "degrees" : "motor degrees"));

  // hero
  const counts = r.counts;
  $("pos-label").textContent = joint_mode ? (u.rel ? "Position (no reference)" : "Joint angle") : "Motor shaft";
  $("pos-value").textContent = counts === null ? "—" : fmt(u.pos(counts), 2);
  // the big number carries a short unit; "from encoder zero" leads the line under it (a long unit wrapped there)
  $("pos-unit").textContent = u.rel ? "°" : u.posUnit;
  $("pos-sub").textContent = counts === null ? "no encoder reading" :
    `${u.rel ? "from encoder zero · " : ""}${counts} counts · ${fmt(counts / 16384, 3)} motor turns`;
  const rpm = r.speed_rpm;
  $("speed-value").textContent = rpm === null ? "—" : fmt(u.spd(rpm), joint_mode ? 1 : 0);
  $("speed-unit").textContent = u.spdUnit;
  $("speed-sub").textContent = rpm === null ? "" : joint_mode ? `${rpm} RPM at the motor` : `${fmt(rpm * 6 * st.gear_ratio, 1)} °/s at the joint`;

  // chips
  const stale = (k) => fresh[k] !== true;
  chip("chip-enabled", r.enabled === null || stale("enabled") ? "motor ?" : r.enabled ? "motor on" : "motor off", r.enabled && !stale("enabled") ? "ok" : "");
  const moving = MOVING.has(r.status);
  chip("chip-status", r.status === null || stale("status") ? "state ?" : moving ? r.status_name : "stopped", moving ? "busy" : "");
  const in1 = r.io === null || stale("io") ? null : r.io & 1;
  const home = in1 === null ? "home sensor ?" : `home: ${homeWords(in1 === 0).join(" · ")}`;
  chip("chip-switch", home, in1 === 0 ? "ok" : "");
  chip("io-big", home, in1 === 0 ? "ok" : "");
  chip("chip-stall", r.stalled === null || stale("stalled") ? "stall ?" : r.stalled ? "STALLED" : "no stall", r.stalled ? "err" : "");
  chip("chip-ref", !joint_mode ? "bench: encoder zero" : noRef ? "no reference" : st.reference.startsWith("homed") ? "homed" : "reference set",
    !joint_mode ? "" : noRef ? "warn" : "ok");
  const L = st.limits;
  const span = (v) => (v === null ? "open" : fmt(v, 1));
  chip("chip-limits", !L.on ? "limits OFF" : L.min === null && L.max === null ? "limits on · none set" : `limits ${span(L.min)} … ${span(L.max)}`,
    !L.on ? "warn" : L.min === null && L.max === null ? "" : "ok");

  // stats
  setStat("r-volts", r.millivolts === null ? "n/a" : `${fmt(r.millivolts / 1000, 2)} V`, fresh.power);
  setStat("r-amps", r.milliamps === null ? "n/a" : `${r.milliamps} mA`, fresh.power);
  setStat("r-error", r.angle_error_deg === null ? "—" : `${fmt(r.angle_error_deg, 3)}° motor`, fresh.angle_error);
  const hs = r.home_status, names = { 0: "going", 1: "ok", 2: "failed" };
  setStat("r-home", hs === null ? "—" : hs.map((x) => names[x] ?? x).join(" / "), fresh.home_status);
  setStat("r-version", r.version ?? "—", true);

  // drive panel
  const on = r.enabled === true;
  $("enable-toggle").classList.toggle("on", on);
  $("enable-toggle").setAttribute("aria-pressed", String(on));
  $("enable-toggle").querySelector(".tlabel").textContent = r.enabled === null ? "Motor ?" : on ? "Motor on" : "Motor off";
  $("ref-needed").classList.toggle("hidden", !noRef);
  renderLimits(st);
  renderProfile(st);
  renderArm(st);
  const busy = testing ? `test: ${st.routine.title}` : st.motion || (moving ? r.status_name : null);
  $("motion-state").textContent = busy || "idle";
  $("motion-state").className = `pill ${busy ? "busy" : ""}`;
  showJogs();
  $("speed-cap-text").textContent = `≤ ${fmt(st.speed_cap, joint_mode ? 1 : 0)} ${u.spdUnit}`;
  $("speed-range").max = st.speed_cap;
  $("speed-range").step = joint_mode ? 0.1 : 1;
  syncBox(["speed-num", "speed-range"], shownSpeed(st.speed), `${st.active}|${st.mode}`);
  ["goto-btn", "step-minus", "step-plus", "jog-minus", "jog-plus", "run-cw", "run-ccw"].forEach((id) => ($(id).disabled = testing || !st.online));

  // setup
  $("cap-text").textContent = `max ${Math.floor(st.joint_speed_ceiling * 10) / 10}`;   // the motor's ceiling, geared
  $("bench-ceiling").textContent = `max ${st.bench_rpm_ceiling}`;
  $("limits-hint").textContent = joint_mode ? `A trial value until Save (Arm settings, above): saved ${fmt(st.arm_settings.saved.max_speed_dps, 1)} °/s.` :
    joint ? `Bench mode's is this machine's, kept as you apply it. 1 motor turn = ${fmt(360 * joint.gear_ratio, 1)}° at ${st.joint}.` : "";
  $("config-sign").textContent = st.config_sign > 0 ? "+1" : "−1";
  $("sign-plus").classList.toggle("on", st.sign > 0);
  $("sign-minus").classList.toggle("on", st.sign < 0);
  $("ref-text").textContent = joint_mode ? `Reference: ${st.reference}` : "";

  // recording
  const rec = st.recording !== null;
  $("rec-toggle").textContent = rec ? `■ Stop (${st.recording})` : "● Record";
  $("rec-toggle").classList.toggle("danger", rec);

  // findings, log footer
  const findings = st.findings.join("\n");
  if (findings !== S.findings) {
    S.findings = findings;
    $("findings").value = findings;
    $("findings-count").textContent = st.findings.length ? `(${st.findings.length})` : "";
  }
  const c = st.counts_bus;
  $("bus-counts").textContent = `sent ${c.tx} · received ${c.rx} · missed ${c.missed} · unparsed ${c.bad}` +
    (st.skipped_reads.length ? ` · skipped (no answer): ${st.skipped_reads.join(", ")}` : "");
  $("log-polls").checked = st.log_polls;

  renderRoutine(st);
  renderMotors(st);
  renderSensors(st);
  if (!S.graphPaused && $("graph").clientWidth) drawGraph(st, u);   // drawn while the Motor tab shows
}

// --- the motor cards ------------------------------------------------------------------------------------------------

function renderMotors(st) {
  const box = $("motor-cards");
  const keys = st.motors.map((m) => m.key);
  for (const key of Object.keys(S.cards)) {
    if (!keys.includes(key)) { S.cards[key].remove(); delete S.cards[key]; }
  }
  st.motors.forEach((m, i) => {
    let card = S.cards[m.key];
    if (!card) {
      card = document.createElement("div");
      card.className = "mcard";
      card.dataset.key = m.key;
      card.innerHTML = `<div class="mc-head"><span class="mc-num"></span><span class="dot"></span><span class="mc-name"></span>` +
        `<span class="mc-id"></span><button class="mc-x" title="Take this motor off the page">×</button></div>` +
        `<div class="mc-value"><span class="v"></span><span class="u"></span></div><div class="mc-sub"></div>` +
        `<div class="mc-home" title="Home sensor: the KY-003 on this board's IN_1, lit while it sees the magnet">` +
        `<span class="led"></span><span class="mh-text"></span><span class="mh-raw"></span></div>` +
        `<div class="mc-jog"><button data-dir="-1" title="Jog while held">◀ Jog</button><button data-dir="1" title="Jog while held">Jog ▶</button></div>`;
      S.cards[m.key] = card;
      bindCard(card, m.key);
    }
    if (box.children[i] !== card) box.insertBefore(card, box.children[i] || null);
    card.classList.toggle("active", m.active);
    card.querySelector(".mc-num").textContent = i + 1;
    card.querySelector(".dot").classList.toggle("on", m.online);
    card.querySelector(".mc-name").textContent = m.joint;
    card.querySelector(".mc-name").classList.toggle("unsaved", m.unsaved);   // a • : trial values not saved
    card.querySelector(".mc-name").title = m.unsaved ? "Values on the page differ from the arm's saved settings (Setup: Arm settings)" : "";
    card.querySelector(".mc-id").textContent = `id ${m.can_id}`;
    card.querySelector(".mc-x").classList.toggle("hidden", m.active || st.motors.length === 1);
    card.querySelector(".v").textContent = m.value === null ? "—" : fmt(m.value, 1);
    card.querySelector(".u").textContent = m.mode === "joint" && !m.referenced ? "° from zero" : m.unit;
    const state = !m.online ? `<span class="bad">offline</span>` : m.stalled ? `<span class="bad">STALLED</span>` :
      offTarget(m) ? `<span class="bad">off target: Set zero</span>` :
      m.testing ? `<span class="busy">test</span>` : m.moving ? `<span class="busy">moving</span>` : "stopped";
    const power = m.enabled === null ? "?" : m.enabled ? `<span class="on">on</span>` : "off";
    card.querySelector(".mc-sub").innerHTML = (m.board_differs ? `<span class="bad">board differs</span> · ` : "") +
      `id ${m.can_id} · ${m.speed === null ? "—" : fmt(m.speed, m.mode === "joint" ? 1 : 0)} ${m.speed_unit} · ${power} · ${state}` +
      (m.limits_on ? "" : ` · <span class="bad">limits off</span>`);
    const home = card.querySelector(".mc-home");
    const [word, raw] = m.switch_on === null ? ["?", ""] : homeWords(m.switch_on);
    home.classList.toggle("on", m.switch_on === true);
    home.querySelector(".mh-text").textContent = `home: ${word}`;
    home.querySelector(".mh-raw").textContent = raw;
  });
  $("halt").textContent = st.motors.length > 1 ? "STOP ALL" : "STOP";
  $("together-open").disabled = st.motors.length < 2;
}

// --- the Sensors tab: every joint's home sensor -------------------------------------------------------------------

function renderSensors(st) {
  const body = $("sensor-table").tBodies[0];
  const rows = [];   // in the joints' order; a joint with no motor on the page gets a row saying so
  for (const j of st.joints) {
    const motors = st.motors.filter((m) => m.joint === j.name);
    if (motors.length) motors.forEach((m) => rows.push({ key: m.key, m }));
    else rows.push({ key: `none:${j.name}`, joint: j });
  }
  const keys = rows.map((r) => r.key);
  for (const key of Object.keys(S.sensorRows)) {
    if (!keys.includes(key)) { S.sensorRows[key].main.remove(); S.sensorRows[key].detail.remove(); delete S.sensorRows[key]; }
  }
  const armed = S.armed && Date.now() < S.armed.until ? S.armed : null;
  rows.forEach((row, i) => {
    let r = S.sensorRows[row.key];
    if (!r) {   // two rows a joint: its sensor and home buttons, then its homing's state and the switch's last edges
      const main = document.createElement("tr"), detail = document.createElement("tr");
      main.className = "s-main";
      detail.className = "s-detail";
      main.innerHTML = `<td><div class="sj-name"></div><div class="sub sj-id"></div></td>` +
        `<td><div class="sensor"><span class="led"></span><span class="s-text"></span></div><div class="sub s-raw"></div></td>` +
        `<td class="s-home"><button class="btn ghost small qh" data-dir="-1"></button><button class="btn ghost small qh" data-dir="1"></button>` +
        `<button class="btn danger small qh-cancel hidden" title="Stop this joint's homing now (STOP for this motor only)">Cancel</button></td>`;
      detail.innerHTML = `<td colspan="3"><span class="s-state"></span><button class="btn danger small s-zero hidden">Set zero</button>` +
        `<span class="s-edges"></span></td>`;
      for (const b of main.querySelectorAll(".qh")) b.onclick = () => homeClick(row.key, Number(b.dataset.dir));
      main.querySelector(".qh-cancel").onclick = () => cancelHome(row.key);
      detail.querySelector(".s-zero").onclick = async () => {
        const res = await api("set_zero", { motor: row.key });
        if (!res.ok) toast(res.error, "err");
      };
      r = S.sensorRows[row.key] = { main, detail };
    }
    if (body.children[2 * i] !== r.main) body.insertBefore(r.main, body.children[2 * i] || null);
    if (body.children[2 * i + 1] !== r.detail) body.insertBefore(r.detail, body.children[2 * i + 1] || null);
    const m = row.m, tr = r.main, dt = r.detail;
    tr.querySelector(".sj-name").textContent = m ? m.joint : row.joint.name;
    tr.querySelector(".sj-id").textContent = m ? `id ${m.can_id}` : row.joint.can_id ? `id ${row.joint.can_id}` : "";
    const on = m ? m.switch_on : null;
    tr.querySelector(".sensor").classList.toggle("on", on === true);
    tr.querySelector(".s-text").textContent = !m ? "no board" : !m.online ? "offline" :
      on === null ? "no reading" : homeWords(on)[0];
    tr.querySelector(".s-raw").textContent = on === null ? "" : homeWords(on)[1];
    // its homing: running, failed, homed - or moves waiting for Set zero
    const test = m && m.test && (m.test.kind === "centre" || m.test.kind === "home") ? m.test : null;
    const running = !!(m && m.testing);
    let state = "", cls = "muted";
    if (offTarget(m)) { state = `lands ${fmt(m.off_target, 2)}° off its targets: moves wait for`; cls = "bad"; }
    else if (test && running) { state = `homing: ${test.progress}`; cls = "busy"; }
    else if (test && test.status === "failed") { state = `homing failed: ${test.error}`; cls = "bad"; }
    else if (m) { state = m.homed ? "homed" : "not homed"; cls = m.homed ? "good" : "muted"; }
    const st_el = dt.querySelector(".s-state");
    st_el.textContent = state;
    st_el.className = `s-state ${cls}`;
    dt.querySelector(".s-zero").classList.toggle("hidden", !offTarget(m));
    // the switch's last edges, in the motor's own unit: the joint's angle, from the encoder's zero, or the shaft's
    const angle = (v) => (v === null || v === undefined ? "—" : `${fmt(v, 1)}°`);
    const unit = !m ? "" : m.mode !== "joint" ? " motor" : m.referenced ? "" : " from zero";
    dt.querySelector(".s-edges").textContent = m ?
      ` · on ${angle(m.switch_on_at)} · off ${angle(m.switch_off_at)}${unit} · ${m.switch_changes} changes` : "";
    // while it homes, its − / + become one Cancel (the user's choice): one click, no arming
    const homing = !!(test && running);
    tr.querySelector(".qh-cancel").classList.toggle("hidden", !homing);
    for (const b of tr.querySelectorAll(".qh")) {
      const dir = Number(b.dataset.dir), sign = dir < 0 ? "−" : "+";
      const isArmed = !!(armed && armed.key === row.key && armed.dir === dir);
      b.textContent = isArmed ? `Home ${sign}?` : `${sign} Home`;
      b.classList.toggle("armed", isArmed);
      b.classList.toggle("hidden", homing);
      b.disabled = !m || !m.online || running || offTarget(m);
      b.title = `Centre-home ${m ? m.joint : row.joint.name}, looking for its switch toward ${sign}`;
    }
  });
}

// A joint's − / + home button: the first click arms it for 3 s, the second starts centre homing that way (a stray
// click alone never moves the arm). A motor in bench mode goes to joint mode first: homing sets the joint's angle.
function homeClick(key, dir) {
  const now = Date.now();
  if (S.armed && S.armed.key === key && S.armed.dir === dir && now < S.armed.until) {
    S.armed = null;
    quickHome(key, dir);
  } else {
    S.armed = { key, dir, until: now + 3000 };
  }
  if (S.st) renderSensors(S.st);
}

// A joint's Cancel (its row, while it homes): STOP for that motor only; the others go on homing.
async function cancelHome(key) {
  const m = S.st && S.st.motors.find((x) => x.key === key);
  const r = await api("cancel_homing", { motor: key });
  toast(`${m ? m.joint : key}: ${r.ok ? r.message : r.error}`, r.ok ? "warn" : "err");
}

async function quickHome(key, dir) {
  const m = S.st && S.st.motors.find((x) => x.key === key);
  const name = m ? m.joint : key;
  if (m && m.mode !== "joint") {
    const r = await api("mode", { mode: "joint", motor: key });
    if (!r.ok) { toast(`${name}: ${r.error}`, "err"); return; }
  }
  const r = await api("routine", { kind: "centre", motor: key,
    params: { trigger: 0, toward: dir, search_speed: num("qh-search"), speed: num("qh-speed"), then_preset: $("qh-preset").checked } });
  if (!r.ok) toast(`${name}: ${r.error}`, "err");
}

async function selectMotor(key) {
  if (key === S.activeKey) return true;
  const r = await api("select_motor", { key });
  if (!r.ok) { toast(r.error, "err"); return false; }
  return true;
}

function bindCard(card, key) {
  card.addEventListener("click", (e) => { if (!e.target.closest("button")) selectMotor(key); });
  card.querySelector(".mc-x").onclick = async () => {
    if (!confirm("Take this motor off the page? (Its board keeps running as it is; STOP still reaches only the motors on the page.)")) return;
    const r = await api("remove_motor", { key });
    if (!r.ok) toast(r.error, "err");
  };
  for (const b of card.querySelectorAll(".mc-jog button")) {
    const dir = Number(b.dataset.dir);
    let held = false;
    b.addEventListener("pointerdown", async (e) => {
      b.setPointerCapture(e.pointerId);
      held = true;
      b.classList.add("held");
      if (key !== S.activeKey && !(await selectMotor(key))) { held = false; b.classList.remove("held"); return; }
      // a click let go while the motor was being picked: no jog (started now, nothing would ever end it)
      if (held) jogStart(dir, key);   // this card's motor, whatever the page still shows
    });
    const letGo = () => { held = false; b.classList.remove("held"); jogEndPointer(key); };
    b.addEventListener("pointerup", letGo);
    b.addEventListener("pointercancel", letGo);
    b.addEventListener("lostpointercapture", letGo);   // the release went elsewhere (the card moved, say)
  }
}

function openTogether() {
  const st = S.st;
  $("together-rows").replaceChildren(...st.motors.map((m) => {
    const tr = document.createElement("tr");
    tr.innerHTML = `<td><b></b> <span class="muted small"></span></td><td class="muted small"></td><td><input type="number" step="0.1"></td><td class="muted small"></td>`;
    tr.querySelector("b").textContent = m.joint;
    tr.querySelector("span").textContent = `id ${m.can_id}`;
    tr.children[1].textContent = m.value === null ? "now —" : `now ${fmt(m.value, 2)}`;
    const input = tr.querySelector("input");
    input.dataset.key = m.key;
    input.value = m.value === null ? "" : round(m.value, 2);
    tr.children[3].textContent = m.mode === "joint" && !m.referenced ? "° from zero" : m.unit;
    return tr;
  }));
  say($("together-msg"), "");
  $("together").showModal();
}

function renderProfile(st) {
  const p = st.profile, sc = p.kind === "scurve";
  const set = (id, v) => { if (document.activeElement !== $(id)) $(id).value = v; };
  $$("#profile-kind button").forEach((b) => b.classList.toggle("on", b.dataset.kind === p.kind));
  $("acc-row").classList.toggle("hidden", sc);
  $("ease-row").classList.toggle("hidden", !sc);
  $("smooth-hint").textContent = sc ? `${p.curve} · ${p.ease_s} s to full speed · more in Tuning` : "acc: 0 = no ramp, larger = steeper";
  set("pf-kind", p.kind);
  set("pf-curve", p.curve);
  set("pf-ease", p.ease_s);
  set("pf-rate", p.rate_hz);
  set("pf-follow", p.follow_acc);
  syncBox(["acc-num", "acc-range", "pf-acc"], p.acc, st.active);
  syncBox(["ease-num", "ease-range"], p.ease_s, st.active);
  $$("#poll-ms button").forEach((b) => b.classList.toggle("on", Number(b.dataset.ms) === st.poll_ms));
  const m = st.microsteps;
  $("micro-note").textContent = m === null ? "Microsteps: not read yet (16 assumed)." :
    `Microsteps ${m}: the board's speed step is ${st.speed_factor === 1 ? "1 RPM" : `${st.speed_factor} RPM (${fmt(1 / st.speed_factor, 0)}× finer)`}` +
    (st.mode === "joint" ? `, ${fmt(st.speed_factor * 6 * st.gear_ratio, 3)} °/s at ${st.joint}.` : ".");
}

// The limits: with a reference the arm's saved ones (Here, a typed angle or × writes arm_settings.json at once), without
// one this run's own; a side not set is open either way. The home angle: the saved one, else 0 (the switch).
function renderLimits(st) {
  const L = st.limits, arm = L.arm, joint = st.mode === "joint";
  $("limits-box").classList.toggle("off", !L.on);
  const sw = $("limits-toggle");
  sw.classList.toggle("on", L.on);
  sw.setAttribute("aria-pressed", String(L.on));
  sw.querySelector(".slabel").textContent = L.on ? "ON" : "OFF";
  const kind = $("limits-kind");
  kind.textContent = arm ? "saved" : "this run";
  kind.className = `chip small-chip ${arm ? "ok" : "warn"}`;
  kind.title = arm ? "The arm's saved limits (arm_settings.json): every program that drives the arm keeps them" :
    "The saved limits are not active: the joint has no reference. These limits are this run's only";
  for (const side of ["min", "max"]) {
    const input = $(`lim-${side}`), v = L[side], set = L[`${side}_set`];
    if (document.activeElement !== input) input.value = v === null ? "" : round(v, 2);
    input.title = v === null ? "no limit this side" : "";
    input.disabled = arm && !joint;
    const clear = $(`lim-${side}-clear`);
    clear.disabled = arm ? !set || !joint : v === null;
    clear.title = arm ? `Clear the saved ${side}: no limit that side (saved at once)` : `Clear the ${side}: no limit that side`;
    const here = $(`lim-${side}-here`);
    here.disabled = arm && !joint;
    here.title = arm ? `Save the ${side} limit where the joint is now (written to arm_settings.json at once)` :
      `Set the ${side} limit where the motor is now (this run only: the joint has no reference)`;
  }
  const preset = $("lim-preset"), presetOk = arm && joint;
  if (document.activeElement !== preset) preset.value = L.preset === null ? "" : round(L.preset, 2);
  preset.disabled = !presetOk;
  preset.placeholder = presetOk ? "none" : arm ? "joint mode" : "home first";
  $("lim-preset-here").disabled = !presetOk;
  $("lim-preset-here").title = presetOk ? "Save the preset where the joint is now: homing ends there (written at once)" :
    "The preset is the joint's angle: home the joint first";
  $("lim-preset-clear").disabled = !presetOk || L.preset === null;
  $("lim-preset-clear").title = "Clear the preset: homing ends at home (saved at once)";
  const home = $("lim-home");
  if (document.activeElement !== home) home.value = round(L.home, 2);
  home.disabled = !joint;
  home.title = (L.home_set ? "The saved home angle" : "No home angle saved: homing calls the switch 0°") +
    ". Type the angle the switch should read: saved at once, and the saved limits, preset and reference move with it";
  $("lim-home-clear").disabled = !joint || !L.home_set;
  $("lim-home-clear").title = "Clear the home angle: the switch is 0° (saved at once; the limits and preset move with it)";
  $("limits-note").textContent = !L.on ? "Off: free movement. Only the speed cap and STOP apply." :
    arm && joint ? "Saved for the arm: Here or a typed angle saves at once, × clears it (no limit that side)." :
    arm ? "The arm's saved limits, in motor degrees: set them in joint mode." :
    `Saved limits not active: no reference (home the joint). These are this run's${L.min === null && L.max === null ? ": none set" : ""}.`;
}

// The Setup tab's Arm settings: the page's value of each, the saved one, and a mark where they differ; Save writes
// the page's; the board's own settings against the saved, and the button that writes the saved ones to it.
function boardText(st, b) {
  if (!b) return "not read";
  const mode = b.work_mode === null ? "mode ?" : `${b.work_mode} ${st.work_modes[b.work_mode] ?? ""}`;
  return [mode, b.current_ma === null ? "? mA" : `${b.current_ma} mA`, b.microsteps === null ? "? µsteps" : `${b.microsteps} µsteps`,
    b.holding_current === null ? "hold ?" : `hold ${(b.holding_current + 1) * 10} %`].join(" · ");
}

function boardValue(st, field, v) {
  if (v === null) return "not readable";
  return field === "work_mode" ? `${v} ${st.work_modes[v] ?? ""}` : field === "current_ma" ? `${v} mA` :
    field === "holding_current" ? `${(v + 1) * 10} %` : String(v);
}

function renderArm(st) {
  const A = st.arm_settings, t = A.trial, s = A.saved, u = new Set(A.unsaved), joint = st.mode === "joint";
  const lim = `${s.min_deg === null ? "open" : `${fmt(s.min_deg, 2)}°`} … ${s.max_deg === null ? "open" : `${fmt(s.max_deg, 2)}°`}`;
  const shape = (p) => (p.kind === "scurve" ? `S-curve ${p.curve}, ${p.ease_s} s` : "board ramp only");
  const recorded = Object.values(s.board).some((v) => v !== null);
  const rows = [
    ["Limits", st.limits.arm ? "saved at once" : "not active: no reference", lim, false],
    ["Preset", "saved at once", s.preset_deg === null ? "none: homing ends at home" : `${fmt(s.preset_deg, 2)}°`, false],
    ["Home angle", "saved at once", s.home_deg === null ? "none: the switch is 0°" : `${fmt(s.home_deg, 2)}°`, false],
    ["Speed limit", `${fmt(t.max_speed_dps, 1)} °/s`, `${fmt(s.max_speed_dps, 1)} °/s`, u.has("max_speed_dps")],
    ["Speed", `${fmt(t.speed_dps, 2)} °/s`, `${fmt(s.speed_dps, 2)} °/s`, u.has("speed_dps")],
    ["Board ramp", `acc ${t.acc}`, `acc ${s.acc}`, u.has("acc")],
    ["Smoothing", shape(t.smoothing), shape(s.smoothing), u.has("smoothing")],
    ["Board", boardText(st, A.board_now), recorded ? boardText(st, s.board) : "not recorded: Save reads it", A.board_diff.length > 0],
  ];
  const key = JSON.stringify([st.joint, rows]);
  if (key !== S.armKey) {
    S.armKey = key;
    $("arm-rows").replaceChildren(...rows.map(([name, page, saved, differs]) => {
      const tr = document.createElement("tr");
      tr.classList.toggle("differs", differs);
      [name, page, saved].forEach((c) => tr.append(Object.assign(document.createElement("td"), { textContent: c })));
      return tr;
    }));
  }
  $("arm-joint").textContent = `· ${st.joint}`;
  $("arm-file").textContent = A.file ? "arm_settings.json" : "arm_settings.json, read only: this run writes no file";
  $("arm-file").title = A.file || "";
  $("arm-save").classList.toggle("ghost", !A.unsaved.length && recorded);
  const diff = A.board_diff;
  $("arm-board").classList.toggle("hidden", !diff.length);
  $("arm-board-text").textContent = diff.length ? `The board differs from the saved settings: ${diff.map((d) =>
    `${d.name} ${boardValue(st, d.field, d.board)} (saved ${boardValue(st, d.field, d.saved)})`).join(", ")}.` : "";
  $("arm-problem").classList.toggle("hidden", !A.smoothing_problem);
  $("arm-problem").textContent = A.smoothing_problem ? `Smoothing: ${A.smoothing_problem}.` : "";
  $("arm-commit").classList.toggle("hidden", A.uncommitted !== true);
  $("arm-commit").textContent = "Saved, not committed yet: arm_settings.json changed in this checkout. Commit it on a branch and open a pull request (or ask a Claude session to).";
  $("speed-head").classList.toggle("unsaved", joint && u.has("speed_dps"));
  $("smooth-head").classList.toggle("unsaved", u.has("acc") || u.has("smoothing"));
  $("speed-limit-head").classList.toggle("unsaved", u.has("max_speed_dps"));
}

function setStat(id, text, fresh) {
  const el = $(id);
  el.textContent = text;
  el.className = fresh ? "" : "stale";
}

// Each joint's Speed (one per mode) and smoothing (the board ramp, the S-curve) are the server's: its own, saved for
// the joint between runs (Bench.speeds, Bench.profile). The boxes show the active motor's; a change goes to the server
// when it is made, and a box takes the server's value again only when that value (or the motor) changes - never
// while it is being typed in or dragged.
function syncBox(ids, value, key) {
  const els = ids.map((id) => $(id)), tag = `${key}|${value}`;
  if (els.includes(document.activeElement) || els.every((el) => el.dataset.seen === tag)) return;
  for (const el of els) { el.value = value; el.dataset.seen = tag; }
}

const shownSpeed = (v) => Math.floor(v * 100 + 1e-6) / 100;   // never above the cap it was held to

// The speed and acc a jog or step of `motor` goes at: the boxes once the page shows that motor; for another (a card's
// Jog picks its motor and starts before the page has caught up) none, so the server takes that motor's own.
function speedFor(motor) {
  return S.st && motor !== S.st.active ? undefined : num("speed-num");
}

function accFor(motor) {
  return S.st && motor !== S.st.active ? undefined : int("acc-num");
}

async function setSpeed(v) {
  $("speed-range").value = v;
  $("speed-num").value = v;
  if (!(v > 0)) return;
  const r = await api("speed", { speed: v });
  if (!r.ok) say($("motion-msg"), r.error, false);
}

async function setAcc(v) {
  for (const id of ["acc-num", "acc-range", "pf-acc"]) $(id).value = v;
  const r = await api("profile", { acc: v });
  if (!r.ok) say($("motion-msg"), r.error, false);
}

function fillDefaults(st, u) {
  const cap = st.speed_cap, joint = st.mode === "joint";
  const here = st.readout.counts === null ? null : u.pos(st.readout.counts);
  const lo = st.window[0] ?? (here ?? 0) - (joint ? 40 : 360), hi = st.window[1] ?? (here ?? 0) + (joint ? 40 : 360);
  const speed = shownSpeed(st.speed);
  $("lim-jspeed").value = st.limits.joint_speed;
  $("lim-brpm").value = st.limits.bench_rpm;
  if (document.activeElement !== $("canid-input")) $("canid-input").value = st.can_id;
  $("joint-select").value = st.joint;
  $("goto-value").value = here === null ? "" : round(here, 2);
  $("step-value").value = joint ? 5 : 90;
  const mid = here === null ? (lo + hi) / 2 : here;
  const span = joint ? Math.min(10, (hi - lo) / 4) : 90;
  const a = round(clamp(mid - span, lo, hi), 1), b = round(clamp(mid + span, lo, hi), 1);
  $("rep-a").value = a; $("rep-b").value = b; $("rep-speed").value = round(speed, 1);
  $("step-size").value = joint ? 5 : 90; $("step-speed").value = round(speed, 1);
  $("sw-a").value = a; $("sw-b").value = b;
  $("sw-speeds").value = (joint ? [0.2, 0.4, 0.6, 0.8, 1].map((f) => round(cap * f, 1)) : [30, 60, 120, 240].filter((s) => s <= cap)).join(" ");
  $("dir-amount").value = joint ? 5 : 90;
  $("dir-speed").value = joint ? round(Math.min(3, cap), 1) : Math.min(30, cap);
  if (joint) {
    $("sz-a").value = round(clamp(st.home_deg + 15, lo, hi), 1);
    $("sz-b").value = round(lo, 1);
    $("sz-speed").value = round(Math.min(2, cap), 1);
    $("ref-deg").value = st.home_deg;
    $("ref-quick").value = st.home_deg;
    $("home-rpm").value = Math.max(1, Math.floor(Math.min(5, cap) / 6 / st.gear_ratio / st.speed_factor));
    $("centre-search").value = round(Math.min(10, cap), 1);
    $("centre-toward").value = st.home_deg > 0 ? "1" : "-1";   // toward the end the joint's switch is near
    $("centre-speed").value = round(Math.min(4, cap), 1);
  } else {
    $("sz-a").value = 180; $("sz-b").value = -180; $("sz-speed").value = Math.min(30, cap);
    $("home-rpm").value = 30;
  }
  homeHint();
}

// the Homing block shows the fields of the method picked: centre (the dashboard's) or edge (the board's own)
function homeMethod() {
  const centre = $("home-method").value === "centre";
  $$(".centre-only").forEach((el) => el.classList.toggle("hidden", !centre));
  $$(".edge-only").forEach((el) => el.classList.toggle("hidden", centre));
}

function homeHint() {
  const st = S.st, value = num("home-rpm");   // the board's speed value: RPM x speed_factor
  $("home-speed-hint").textContent = st && Number.isFinite(value) ? `= ${fmt(value * st.speed_factor * 6 * st.gear_ratio, 1)} °/s` : "";
}

// --- graph ----------------------------------------------------------------------------------------------------------

function niceStep(range, ticks) {
  const raw = range / ticks, mag = 10 ** Math.floor(Math.log10(raw || 1)), n = raw / mag;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
}

function prep(canvas) {
  const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// One plot: a y grid, dashed level `lines`, and each of `series` ({xs, ys, color, dash}) on shared axes.
function pane(ctx, box, series, xr, yr, label, lines = []) {
  const { x, y, w, h } = box;
  let [y0, y1] = yr;
  if (!(y1 - y0 > 1e-9)) { y0 -= 1; y1 += 1; }
  const pad = (y1 - y0) * 0.1;
  y0 -= pad; y1 += pad * 2.2;
  const sx = (v) => x + ((v - xr[0]) / (xr[1] - xr[0])) * w;
  const sy = (v) => y + h - ((v - y0) / (y1 - y0)) * h;
  ctx.lineWidth = 1;
  ctx.strokeStyle = css("--grid");
  ctx.fillStyle = css("--faint");
  ctx.font = "11px system-ui";
  const step = niceStep(y1 - y0, 4);
  const digits = clamp(-Math.floor(Math.log10(step)), 0, 5);   // enough decimals to tell the ticks apart
  for (let v = Math.ceil(y0 / step) * step; v <= y1; v += step) {
    ctx.beginPath(); ctx.moveTo(x, sy(v)); ctx.lineTo(x + w, sy(v)); ctx.stroke();
    ctx.fillText(fmt(Math.abs(v) < step / 1e6 ? 0 : v, digits), x + w + 6, sy(v) + 4);
  }
  for (const [v, c] of lines) {
    if (v < y0 || v > y1) continue;
    ctx.save(); ctx.setLineDash([5, 4]); ctx.strokeStyle = c;
    ctx.beginPath(); ctx.moveTo(x, sy(v)); ctx.lineTo(x + w, sy(v)); ctx.stroke(); ctx.restore();
  }
  for (const { xs, ys, color, dash } of series) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = dash ? 1.5 : 2;
    if (dash) ctx.setLineDash([6, 4]);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < xs.length; i++) {
      if (ys[i] === null || Number.isNaN(ys[i])) { started = false; continue; }
      if (!started) { ctx.moveTo(sx(xs[i]), sy(ys[i])); started = true; } else ctx.lineTo(sx(xs[i]), sy(ys[i]));
    }
    ctx.stroke();
    ctx.restore();
  }
  if (label) {
    ctx.fillStyle = series.length ? series[0].color : css("--muted");
    ctx.font = "600 12px system-ui";
    ctx.fillText(label, x + 4, y + 14);
  }
}

// Speed worked out from the encoder: the position's slope over about 50 ms each side, in the mode's speed unit.
function encoderSpeed(pts, pos, joint) {
  const n = pts.length, out = new Array(n).fill(null);
  if (n < 2) return out;
  const spacing = (pts[n - 1][1] - pts[0][1]) / (n - 1);
  const k = clamp(Math.round(0.05 / (spacing || 0.02)), 3, 25);
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - k), b = Math.min(n - 1, i + k), dt = pts[b][1] - pts[a][1];
    if (dt > 0) out[i] = (pos[b] - pos[a]) / dt / (joint ? 1 : 6);   // deg/s at the joint; motor deg/s / 6 = RPM
  }
  return out;
}

// [lo, hi] widened about its middle to at least `span`.
function atLeast([lo, hi], span) {
  const mid = (lo + hi) / 2;
  return hi - lo >= span ? [lo, hi] : [mid - span / 2, mid + span / 2];
}

// The graph's tightest zoom. A still motor's encoder dithers by one count (0.022° at the motor), and an axis fitted
// to the data alone zooms in until that dither fills the pane. The position axis spans at least 2° in bench mode and,
// in joint mode, 0.1° or 2° of motor turn through the gear, whichever is more; the speed axis at least ±1 RPM in bench
// mode and, in joint mode, ±1 °/s or ±1 RPM at the motor, whichever is more. One count is then at most about 1/90 of
// the axis on every joint, and a still motor draws flat.
const POS_FLOOR = { motor: 2, joint: 0.1 }, SPD_FLOOR = 1;

function drawGraph(st, u) {
  const { ctx, w, h } = prep($("graph"));
  if (!S.samples.length) {
    ctx.fillStyle = css("--muted"); ctx.font = "13px system-ui";
    ctx.fillText(st.online ? "waiting for the encoder …" : "board offline: no readings", 12, h / 2);
    return;
  }
  const joint = st.mode === "joint";
  const span = S.graphSpan, tEnd = S.samples[S.samples.length - 1][1];
  const pts = S.samples.filter((s) => s[1] >= tEnd - span && s[2] !== null);
  const xs = pts.map((s) => s[1] - tEnd), pos = pts.map((s) => u.pos(s[2]));
  const spd = S.speedSrc === "encoder" ? encoderSpeed(pts, pos, joint) : pts.map((s) => (s[3] === null ? null : u.spd(s[3])));
  // the commanded speed: RPM signed with the encoder's count -> the shown unit, signed with the shown position
  const toUnit = (c) => (joint ? st.sign * c * 6 * st.gear_ratio : c);
  const cmd = pts.map((s) => (s[8] === null || s[8] === undefined ? null : toUnit(s[8])));
  const showCmd = S.showCmd && cmd.some((v) => v !== null);
  const right = 54, gap = 16, ph = (h - gap - 16) * 0.64, sh = h - gap - 16 - ph;
  const ok = (a) => a.filter((v) => v !== null && Number.isFinite(v));
  const pr = ok(pos), sr = ok(spd).concat(showCmd ? ok(cmd) : []);
  const lines = st.window.filter((v) => v !== null).map((v) => [v, css("--warn")]);
  const posFloor = joint ? Math.max(POS_FLOOR.joint, POS_FLOOR.motor * st.gear_ratio) : POS_FLOOR.motor;
  const spdFloor = joint ? Math.max(SPD_FLOOR, 6 * st.gear_ratio) : SPD_FLOOR;   // 1 RPM = 6 °/s at the motor
  pane(ctx, { x: 4, y: 2, w: w - right - 4, h: ph }, [{ xs, ys: pos, color: css("--pos") }], [-span, 0],
    atLeast([Math.min(...pr), Math.max(...pr)], posFloor), `position (${u.posUnit})`, lines);
  const speedSeries = [{ xs, ys: spd, color: css("--spd") }];
  if (showCmd) speedSeries.push({ xs, ys: cmd, color: css("--ok"), dash: true });
  pane(ctx, { x: 4, y: ph + gap, w: w - right - 4, h: sh }, speedSeries, [-span, 0], [Math.min(-spdFloor, ...sr), Math.max(spdFloor, ...sr)],
    `speed (${u.spdUnit}, ${S.speedSrc === "encoder" ? "from the encoder" : "board"})${showCmd ? "   - - commanded" : ""}`);
  ctx.fillStyle = css("--faint"); ctx.font = "11px system-ui";
  const tstep = niceStep(span, 6);
  for (let t = -Math.floor(span / tstep) * tstep; t <= 0; t += tstep) {
    ctx.fillText(`${fmt(t, 0)} s`, 4 + ((t + span) / span) * (w - right - 4) - 10, h - 2);
  }
}

function drawChart(canvas, chart) {
  const { ctx, w, h } = prep(canvas);
  const names = Object.keys(chart.series).filter((k) => chart.series[k].length);
  if (!names.length) return;
  const all = names.flatMap((k) => chart.series[k]);
  const xr = [Math.min(...all.map((p) => p[0])), Math.max(...all.map((p) => p[0]))];
  if (xr[1] - xr[0] < 1e-9) { xr[0] -= 1; xr[1] += 1; }
  const yr = [Math.min(...all.map((p) => p[1])), Math.max(...all.map((p) => p[1]))];
  const colors = [css("--pos"), css("--spd"), css("--ok"), css("--warn"), css("--err")];
  names.forEach((k, i) => {
    const pts = chart.series[k];
    pane(ctx, { x: 4, y: 18, w: w - 52, h: h - 36 }, [{ xs: pts.map((p) => p[0]), ys: pts.map((p) => p[1]), color: colors[i % 5] }],
      xr, yr, "");
    ctx.fillStyle = colors[i % 5]; ctx.font = "600 11px system-ui";
    ctx.fillText(k, 6 + i * 150, 11);
  });
  ctx.fillStyle = css("--faint"); ctx.font = "11px system-ui";
  ctx.fillText(`${chart.x}: ${fmt(xr[0], 2)} … ${fmt(xr[1], 2)}`, 6, h - 2);
}

// --- tests ----------------------------------------------------------------------------------------------------------

function showTest(kind) {
  $$(".testform").forEach((f) => f.classList.toggle("hidden", f.dataset.kind !== kind));
  $("test-about").textContent = TESTS[kind] || "";
}

function renderRoutine(st) {
  const r = st.routine, dlg = $("question");
  $("routine-cancel").disabled = !active(r);
  $("test-start").disabled = active(r);
  if (!r) return;
  $("routine-box").classList.remove("hidden");
  $("routine-title").textContent = r.title;
  $("routine-status").textContent = r.status;
  $("routine-status").className = `pill ${r.status === "done" ? "ok" : r.status === "failed" ? "err" : r.status === "cancelled" ? "warn" : "busy"}`;
  $("routine-progress").textContent = active(r) ? r.progress : "";
  say($("routine-error"), r.error || "", r.error ? false : undefined);
  const key = `${r.started}|${r.status}|${r.summary.length}`;
  if (key !== S.routineKey) {
    S.routineKey = key;
    $("routine-summary").replaceChildren(...r.summary.map((line) => Object.assign(document.createElement("li"), { textContent: line })));
  }
  const tkey = `${r.started}|${r.row_count}`;
  if (tkey !== S.routineTable) {
    S.routineTable = tkey;
    const head = document.createElement("tr");
    r.columns.forEach((c) => head.append(Object.assign(document.createElement("th"), { textContent: c })));
    $("routine-table").querySelector("thead").replaceChildren(head);
    $("routine-table").querySelector("tbody").replaceChildren(...r.rows.slice(-400).map((row) => {
      const tr = document.createElement("tr");
      row.forEach((v) => tr.append(Object.assign(document.createElement("td"), { textContent: v === null ? "—" : v })));
      return tr;
    }));
  }
  $("routine-chart").classList.toggle("hidden", !r.chart);
  if (r.chart) drawChart($("routine-chart"), r.chart);
  if (r.question) {
    const qkey = `${r.started}|${r.question.text}`;
    if (qkey !== S.questionKey) {
      S.questionKey = qkey;
      $("question-title").textContent = r.title;
      $("question-text").textContent = r.question.text;
      $("question-options").replaceChildren(...r.question.options.map((opt, i) => {
        const b = document.createElement("button");
        b.className = i === 0 ? "btn" : "btn ghost";
        b.textContent = opt;
        b.onclick = () => { api("routine_answer", { answer: opt }); dlg.close(); };
        return b;
      }));
      if (!dlg.open) dlg.showModal();
    }
  } else {
    S.questionKey = null;
    if (dlg.open) dlg.close();
  }
}

function testParams(kind) {
  switch (kind) {
    case "repeat": return { a: num("rep-a"), b: num("rep-b"), cycles: int("rep-cycles"), speed: num("rep-speed"), acc: int("rep-acc"), dwell: num("rep-dwell") };
    case "step": return { step: num("step-size"), speed: num("step-speed"), acc: int("step-acc"), duration: num("step-duration") };
    case "sweep": return { a: num("sw-a"), b: num("sw-b"), speeds: $("sw-speeds").value, acc: int("sw-acc") };
    case "direction": return { amount: num("dir-amount"), speed: num("dir-speed") };
    case "switch": return { a: num("sz-a"), b: num("sz-b"), speed: num("sz-speed"), acc: int("acc-num") };
    case "home": {
      const mode = $("home-mode").value;
      return { trigger: int("home-trig"), direction: int("home-dir"), rpm: int("home-rpm"), end_limit: int("home-end"),
               hm_mode: mode === "none" ? null : parseInt(mode, 10), then_preset: $("qh-preset").checked };
    }
    case "centre": return { trigger: int("home-trig"), toward: int("centre-toward"), search_speed: num("centre-search"),
                            speed: num("centre-speed"), acc: int("acc-num"), then_preset: $("qh-preset").checked };
    default: return {};
  }
}

async function startTest(kind, el) {
  const r = await api("routine", { kind, params: testParams(kind) });
  if (!r.ok) { toast(r.error, "err"); say(el, r.error, false); }
}

function homeNow(el) {
  const st = S.st;
  if ($("home-method").value === "centre") {
    const way = $("centre-toward").value === "1" ? "+" : "−";
    if (confirm(`Centre-home ${st.joint}: it turns toward ${way} at ${$("centre-search").value} °/s until the switch turns on, backs off, passes through the switch at ${$("centre-speed").value} °/s one way and back, and sets the home angle, ${st.home_deg}°, at the middle.\n\nWatch it, and press STOP if it heads away from the switch. (Homing settings: Setup tab.)`)) {
      startTest("centre", el);
    }
    return;
  }
  const dir = $("home-dir").value === "1" ? "CCW" : "CW";
  if (confirm(`Home ${st.joint}: it turns ${dir} at ${$("home-rpm").value} RPM until the switch turns on.\n\nWatch it, and press STOP if it heads the wrong way. (Homing settings: Setup tab.)`)) {
    startTest("home", el);
  }
}

// --- board settings -------------------------------------------------------------------------------------------------

async function readSettings(msgEl) {
  say(msgEl, "reading …");
  const r = await api("read_settings");
  if (!r.ok) { say(msgEl, r.error, false); return; }
  const names = { "82": "work mode", "83": "current mA", "84": "microsteps", "88": "stall protection", "89": "interpolation (MPlyer)",
    "8A": "bitrate (2 = 500K)", "8B": "CAN id", "8C": "response mode", "9B": "holding current (0-8 = 10-90 %)", "9E": "limit remap" };
  $("settings-table").querySelector("tbody").replaceChildren(...Object.entries(r.settings).map(([code, v]) => {
    const tr = document.createElement("tr");
    const shown = v === null ? "no reply" : v.value === null ? "not readable" : code === "82" ? `${v.value} ${S.st.work_modes[v.value] ?? ""}` : String(v.value);
    [names[code] ?? `0x${code}`, shown].forEach((c) => tr.append(Object.assign(document.createElement("td"), { textContent: c })));
    const input = $(`set-${code}`);
    if (input && v && v.value !== null) input.value = String(v.value);
    return tr;
  }));
  const missing = Object.values(r.settings).filter((v) => v === null).length;
  say(msgEl, missing === Object.keys(r.settings).length ? "no reply to 0x00 reads (firmware before V1.0.6?)" : "read", missing < Object.keys(r.settings).length);
}

// --- log ------------------------------------------------------------------------------------------------------------

function addLog(entries) {
  const tbody = $("log-table").querySelector("tbody");
  const rows = entries.slice().reverse().map((e) => {
    const tr = document.createElement("tr");
    tr.className = e.direction;
    const t = new Date(e.t * 1000);
    [`${t.toLocaleTimeString([], { hour12: false })}.${String(t.getMilliseconds()).padStart(3, "0")}`,
      e.direction === "tx" ? "→" : e.direction === "rx" ? "←" : "•",
      e.can_id === null ? "" : `0x${e.can_id.toString(16).padStart(2, "0")}`, e.hex, e.text].forEach((c, i) => {
      tr.append(Object.assign(document.createElement("td"), { textContent: c, className: i === 1 ? "dir" : i === 4 ? "text" : "" }));
    });
    return tr;
  });
  tbody.prepend(...rows);
  while (tbody.children.length > 1500) tbody.lastChild.remove();
}

// --- jog, stop ------------------------------------------------------------------------------------------------------

// Jogs run per motor, several at once (the number keys hold one per joint): S.jogs maps a motor's key to its jog,
// {dir, by, timer}, `by` being what holds it - a number key's code, "arrow" (Shift + ← / →) or "pointer" (a button) -
// so letting go of that ends that jog and no other. Each sends its own keep-alives; the server runs each motor's jog
// on its own (Bench.jog) and stops one whose keep-alives stop.
function jogStart(dir, motor = S.activeKey, by = "pointer") {
  const running = S.jogs[motor];
  if (running && running.dir === dir) { running.by = by; return; }
  jogStop(true, motor);
  const jog = { dir, by, timer: null };
  S.jogs[motor] = jog;
  showJogs();
  const mine = () => S.jogs[motor] === jog;   // not a later jog of this motor
  const send = async () => {
    if (!mine()) return;
    const r = await api("jog", { direction: dir, speed: speedFor(motor), acc: accFor(motor), motor });
    if (!r.ok && mine()) { say($("motion-msg"), r.error, false); jogStop(true, motor); }
  };
  send();
  jog.timer = setInterval(send, 100);
}

// Stop the keep-alives of `motor`'s jog - of every motor's when none is given - and, with `release`, ease it out.
function jogStop(release, motor) {
  for (const m of motor === undefined ? Object.keys(S.jogs) : [motor]) {
    const jog = S.jogs[m];
    if (!jog) continue;
    clearInterval(jog.timer);
    delete S.jogs[m];
    if (release) api("jog_release", { motor: m });
  }
  showJogs();
}

function jogEnd(motor) {   // lost focus, a hidden tab: every jog
  jogStop(true, motor);
}

function jogEndPointer(motor) {   // a released button: its motor's jog, unless a key holds that one now
  const jog = S.jogs[motor];
  if (jog && jog.by === "pointer") jogStop(true, motor);
}

function jogEndBy(by, dir = 0) {   // a released key: the jogs it holds (an arrow: only the jog its way)
  for (const [m, jog] of Object.entries(S.jogs)) if (jog.by === by && (!dir || jog.dir === dir)) jogStop(true, m);
}

function showJogs() {   // the panel's ◀ ▶ light for the shown motor's jog
  const jog = S.jogs[S.activeKey];
  $("jog-plus").classList.toggle("held", !!jog && jog.dir > 0);
  $("jog-minus").classList.toggle("held", !!jog && jog.dir < 0);
}

// Step and jog never share an input: ← / → (and the Step row's − / +) step by the Step amount, once per press;
// Shift + ← / → and the ◀ ▶ buttons jog while held.

// The number row jogs each joint while held, two keys a joint in config.JOINTS' order, − then +: 1 2 base_yaw, 3 4
// shoulder_pitch, 5 6 elbow_pitch, 7 8 forearm_roll, 9 0 wrist_pitch, - = wrist_roll (the user's layout), several
// joints at once. By the key's place (KeyboardEvent.code), whatever the keyboard's layout or Shift. The page stays on
// the motor it shows (the user's choice), and each jog goes at its joint's own Speed and smoothing. A joint's second
// key pressed while its first is held turns it round; letting go of the key that set its way ends it.
const JOG_KEYS = ["Digit1", "Digit2", "Digit3", "Digit4", "Digit5", "Digit6", "Digit7", "Digit8", "Digit9", "Digit0",
  "Minus", "Equal"];

function keyJog(code) {
  const i = JOG_KEYS.indexOf(code), st = S.st;
  const joint = st && st.joints[Math.floor(i / 2)];
  if (!joint) return;
  const m = st.motors.find((x) => x.joint === joint.name);
  if (!m) { say($("motion-msg"), `${joint.name} is not on the page`, false); return; }
  jogStart(i % 2 ? 1 : -1, m.key, code);
}

function stepBy(dir, motor = S.activeKey) {
  act("step", { delta: dir * num("step-value"), speed: speedFor(motor), acc: accFor(motor), motor }, $("motion-msg"),
    `step ${dir > 0 ? "+" : "−"}${$("step-value").value}`);
}

function bindJog(id, dir) {
  const el = $(id);
  let motor = null;   // the motor this press jogs: the page may switch to another while it is held
  const letGo = () => { if (motor !== null) { jogEndPointer(motor); motor = null; } };
  el.addEventListener("pointerdown", (e) => {
    if (el.disabled) return;
    el.setPointerCapture(e.pointerId);
    motor = S.activeKey;
    jogStart(dir, motor);
  });
  el.addEventListener("pointerup", letGo);
  el.addEventListener("pointercancel", letGo);
  el.addEventListener("lostpointercapture", letGo);   // the release went elsewhere
}

function nudgeSpeed(d) {
  const st = S.st;
  if (!st) return;
  const inc = st.mode === "bench" ? 10 : st.speed_cap <= 5 ? 0.5 : 1;
  const v = round(clamp(num("speed-num") + d * inc, inc, st.speed_cap), 1);
  setSpeed(v);
  say($("motion-msg"), `speed ${v} ${st.mode === "bench" ? "RPM" : "°/s"}`, true);
}

// Text and number boxes keep their keys; sliders and buttons do not (an arrow there moves the motor).
function typing(e) {
  const t = e.target;
  if (!t || !t.tagName) return false;
  if (t.tagName === "INPUT") return !["range", "checkbox", "button"].includes(t.type);
  return t.tagName === "TEXTAREA" || t.tagName === "SELECT";
}

async function halt() {
  jogStop(false);
  if ($("question").open) $("question").close();
  const r = await api("halt");
  toast(r.ok ? r.message : r.error, r.ok ? "warn" : "err");
}

// --- wiring ---------------------------------------------------------------------------------------------------------

function bind() {
  $("halt").onclick = halt;
  $("q-stop").onclick = halt;   // the dialog's backdrop covers the panel's STOP
  $("together-stop").onclick = halt;

  // motors: add, find, move together
  $("add-joint").onchange = () => {
    const j = S.st && S.st.joints.find((x) => x.name === $("add-joint").value);
    if (j && j.can_id) $("add-id").value = j.can_id;
  };
  $("add-go").onclick = async () => {
    const r = await api("add_motor", { joint: $("add-joint").value, can_id: int("add-id"), activate: true });
    toast(r.ok ? `${$("add-joint").value} added` : r.error, r.ok ? "info" : "err");
  };
  $("add-find").onclick = async () => {
    $("add-find").disabled = true;
    const r = await api("discover", { first: 1, last: 16 });
    $("add-find").disabled = false;
    toast(r.ok ? r.message : r.error, r.ok ? "info" : "err");
  };
  $("together-open").onclick = openTogether;
  $("together-cancel").onclick = () => $("together").close();
  $("together-pct").oninput = () => ($("together-pct-text").textContent = `${$("together-pct").value} % of each cap`);
  $("together").addEventListener("cancel", (e) => { e.preventDefault(); halt(); });   // Esc is STOP here too
  $("together-go").onclick = async () => {
    const targets = {};
    for (const input of $("together-rows").querySelectorAll("input")) if (input.value !== "") targets[input.dataset.key] = parseFloat(input.value);
    say($("together-msg"), "starting …");
    const r = await api("move_together", { targets, speed_pct: num("together-pct"), together: $("together-sync").checked });
    say($("together-msg"), r.ok ? r.message : r.error, r.ok);
    if (r.ok) setTimeout(() => $("together").close(), 600);
  };
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") { e.preventDefault(); halt(); return; }
    if (typing(e)) return;
    if (e.key === " ") {
      e.preventDefault();
      if (document.activeElement && document.activeElement.blur) document.activeElement.blur();   // no button re-fires on keyup
      halt();
      return;
    }
    if (JOG_KEYS.includes(e.code) && !(e.metaKey || e.ctrlKey || e.altKey) && !document.querySelector("dialog[open]")) {
      e.preventDefault();   // the browser's own shortcuts (Cmd + - / = zoom) have a modifier and stay theirs
      if (!e.repeat) keyJog(e.code);
      return;
    }
    const dir = { ArrowRight: 1, ArrowLeft: -1 }[e.key];
    if (dir) {
      e.preventDefault();
      if (e.repeat || $(dir > 0 ? "jog-plus" : "jog-minus").disabled) return;   // one press, one step
      if (e.shiftKey) jogStart(dir, S.activeKey, "arrow"); else stepBy(dir);
      return;
    }
    if (e.key === "ArrowUp" || e.key === "ArrowDown") { e.preventDefault(); nudgeSpeed(e.key === "ArrowUp" ? 1 : -1); }
  });
  document.addEventListener("keyup", (e) => {
    if (e.key === " " && !typing(e)) e.preventDefault();
    if (JOG_KEYS.includes(e.code)) { jogEndBy(e.code); return; }   // a joint's number key: the jog it holds
    // letting go of the arrow, or of Shift, ends the arrows' jog
    if (e.key === "ArrowRight" || e.key === "ArrowLeft") jogEndBy("arrow", e.key === "ArrowRight" ? 1 : -1);
    if (e.key === "Shift") jogEndBy("arrow");
  });
  window.addEventListener("blur", () => jogEnd());   // every jog: no key-up comes while the page is not in front
  document.addEventListener("visibilitychange", () => { if (document.hidden) jogEnd(); });
  $("question").addEventListener("cancel", (e) => { e.preventDefault(); halt(); });   // Esc in the dialog is STOP too

  $("mode-joint").onclick = () => act("mode", { mode: "joint" }, $("motion-msg"), "joint mode");
  $("mode-bench").onclick = () => act("mode", { mode: "bench" }, $("motion-msg"), "bench mode");
  $("enable-toggle").onclick = () => {
    const on = S.st && S.st.readout.enabled === true;
    if (on && !confirm("Turning the motor off frees the shaft: a loaded joint falls. Support the arm first.\n\nTurn it off?")) return;
    act("enable", { on: !on }, $("motion-msg"), on ? "motor off" : "motor on");
  };
  $("ref-home").onclick = () => homeNow($("motion-msg"));
  $("ref-quick-set").onclick = () => act("reference", { deg: num("ref-quick") }, $("motion-msg"), "reference set");
  bindJog("jog-minus", -1);
  bindJog("jog-plus", 1);
  // Speed and Board ramp: the other box follows as you drag or type; the motor keeps the value once it is set
  $("speed-range").oninput = () => ($("speed-num").value = $("speed-range").value);
  $("speed-num").oninput = () => ($("speed-range").value = $("speed-num").value);
  $("speed-range").onchange = () => setSpeed(num("speed-range"));
  $("speed-num").onchange = () => setSpeed(num("speed-num"));
  $("acc-range").oninput = () => ($("acc-num").value = $("acc-range").value);
  $("acc-num").oninput = () => ($("acc-range").value = $("acc-num").value);
  $("acc-range").onchange = () => setAcc(int("acc-range"));
  $("acc-num").onchange = () => setAcc(int("acc-num"));
  const move = (extra) => ({ speed: num("speed-num"), acc: int("acc-num"), ...extra });
  $("goto-btn").onclick = () => act("move", move({ value: num("goto-value") }), $("motion-msg"), "moving");
  $("goto-value").addEventListener("keydown", (e) => { if (e.key === "Enter") $("goto-btn").click(); });
  $("step-minus").onclick = () => stepBy(-1);
  $("step-plus").onclick = () => stepBy(1);
  $("limits-toggle").onclick = () => {
    const on = !!(S.st && S.st.limits.on);
    act("limits_on", { on: !on }, $("lim-msg"), on ? "limits off: free movement" : "limits on");
  };
  for (const side of ["min", "max"]) {   // their messages under the Limits box (the user's choice)
    const input = $(`lim-${side}`);
    $(`lim-${side}-here`).onclick = () => act("limit", { side, here: true }, $("lim-msg"));   // the server says what
    $(`lim-${side}-clear`).onclick = () => act("limit", { side, value: null }, $("lim-msg"));   // it did (saved or not)
    input.addEventListener("change", () => {
      act("limit", { side, value: input.value === "" ? null : parseFloat(input.value) }, $("lim-msg"));
    });
    input.addEventListener("keydown", (e) => { if (e.key === "Enter") input.blur(); });
  }
  $("run-cw").onclick = () => act("run", { cw: true, rpm: num("run-rpm"), acc: int("acc-num") }, $("motion-msg"), "running CW");
  $("run-ccw").onclick = () => act("run", { cw: false, rpm: num("run-rpm"), acc: int("acc-num") }, $("motion-msg"), "running CCW");
  $("soft-stop").onclick = () => { jogStop(false, S.activeKey); act("stop", {}, $("motion-msg"), "stopping"); };   // the shown motor's

  for (const b of $$("#graph-window button")) {
    b.onclick = () => { S.graphSpan = Number(b.dataset.s); $$("#graph-window button").forEach((x) => x.classList.toggle("on", x === b)); };
  }
  $("graph-pause").onclick = () => { S.graphPaused = !S.graphPaused; $("graph-pause").textContent = S.graphPaused ? "Resume" : "Pause"; };
  $("rec-toggle").onclick = () => api("record", { on: !(S.st && S.st.recording !== null) });
  $("rec-download").onclick = () => download("/api/record.csv", `recording-${S.st ? S.st.joint : "board"}-${stamp()}.csv`);

  for (const tab of $$("#tabs button")) {
    tab.onclick = () => {
      $$("#tabs button").forEach((t) => t.classList.toggle("active", t === tab));
      $$(".pane").forEach((p) => p.classList.toggle("hidden", p.id !== `tab-${tab.dataset.tab}`));
    };
  }
  $$("#tabs button").find((t) => location.hash === `#${t.dataset.tab}`)?.click();   // a link to a tab: /#homing

  $("board-apply").onclick = () => act("select", { joint: $("joint-select").value, can_id: int("canid-input") }, $("motion-msg"));
  $("joint-select").onchange = () => {
    const j = S.st && S.st.joints.find((x) => x.name === $("joint-select").value);
    if (j && j.can_id) $("canid-input").value = j.can_id;
  };
  $("scan-go").onclick = async () => {
    $("scan-result").textContent = "scanning ids 1–16 …";
    const r = await api("scan", { first: 1, last: 16 });
    $("scan-result").textContent = !r.ok ? r.error : !r.found.length ? "no board answered (ids 1–16)" :
      r.found.map((f) => `id ${f.can_id}: ${f.board}, fw ${f.firmware}`).join(" · ");
  };
  $("limits-apply").onclick = () => {
    const body = S.st.mode === "joint" ? { joint_speed: num("lim-jspeed") } : { bench_rpm: num("lim-brpm") };
    act("speed_limits", body, $("limits-msg"), "applied").then((r) => { if (r.ok) S.context = null; });
  };
  $("lim-preset-here").onclick = () => act("preset", { here: true }, $("lim-msg"));
  $("lim-preset-clear").onclick = () => act("preset", { value: null }, $("lim-msg"));
  $("lim-preset").addEventListener("change", () => {
    act("preset", { value: $("lim-preset").value === "" ? null : parseFloat($("lim-preset").value) }, $("lim-msg"));
  });
  $("lim-preset").addEventListener("keydown", (e) => { if (e.key === "Enter") $("lim-preset").blur(); });
  $("lim-home-clear").onclick = () => act("home_angle", { value: null }, $("lim-msg"));
  $("lim-home").addEventListener("change", () => {   // an emptied box puts the shown angle back (× clears it)
    if ($("lim-home").value !== "") act("home_angle", { value: parseFloat($("lim-home").value) }, $("lim-msg"));
  });
  $("lim-home").addEventListener("keydown", (e) => { if (e.key === "Enter") $("lim-home").blur(); });
  // the Homing tab's "then go to preset": on unless turned off in this browser
  $("qh-preset").checked = localStorage.getItem("homing.then_preset") !== "off";
  $("qh-preset").onchange = () => localStorage.setItem("homing.then_preset", $("qh-preset").checked ? "on" : "off");
  $("arm-save").onclick = () => act("save_settings", {}, $("arm-msg"));
  $("arm-board-write").onclick = () => {
    const st = S.st, diff = st.arm_settings.board_diff;
    if (!diff.length) return;
    const list = diff.map((d) => `${d.name} ${boardValue(st, d.field, d.saved)}`).join(", ");
    if (confirm(`Write the saved board settings to ${st.joint}'s board (id ${st.can_id}): ${list}? They are saved on the board.`)) {
      act("write_saved_board", {}, $("arm-msg"));
    }
  };
  $("sign-plus").onclick = () => act("sign", { sign: 1 }, $("ref-msg"), "sign +1");
  $("sign-minus").onclick = () => act("sign", { sign: -1 }, $("ref-msg"), "sign −1");
  $("ref-set").onclick = () => act("reference", { deg: num("ref-deg") }, $("ref-msg"), "reference set");
  $("ref-clear").onclick = () => act("clear_reference", {}, $("ref-msg"), "reference cleared");
  $("home-rpm").oninput = homeHint;
  $("home-method").onchange = homeMethod;
  homeMethod();
  $("home-go").onclick = () => homeNow($("homing-msg"));
  $("zero-set").onclick = () => { if (confirm("Make this position the board's encoder zero (0x92)?")) act("set_zero", {}, $("homing-msg"), "zero set"); };
  $("stall-release").onclick = () => act("release_stall", {}, $("homing-msg"), "stall released");
  $("calibrate").onclick = () => { if (confirm("Calibration turns the motor by itself: it must be unloaded, out of the arm. Continue?")) startTest("calibrate", $("homing-msg")); };

  $("test-kind").onchange = () => showTest($("test-kind").value);
  $("test-start").onclick = () => startTest($("test-kind").value, null);
  $("routine-cancel").onclick = () => api("routine_cancel");
  $("routine-csv").onclick = () => download("/api/routine.csv", `${S.st && S.st.routine ? S.st.routine.kind : "test"}-${S.st ? S.st.joint : ""}-${stamp()}.csv`);
  $("findings-copy").onclick = async () => {
    try { await navigator.clipboard.writeText($("findings").value); toast("Findings copied"); } catch { $("findings").select(); }
  };
  $("findings-clear").onclick = () => api("clear_findings");
  $("sensors-clear").onclick = () => S.st && S.st.motors.forEach((m) => api("clear_switch_log", { motor: m.key }));

  $("settings-read").onclick = () => readSettings($("settings-msg"));
  $("tune-read").onclick = () => readSettings($("tune-msg"));

  // the motor's smoothing (left panel and Tuning tab): its own, kept for its joint
  const sendProfile = (values, okText = "profile set") => act("profile", values, $("motion-msg"), okText);
  $$("#profile-kind button").forEach((b) => (b.onclick = () => sendProfile({ kind: b.dataset.kind }, b.textContent)));
  $("ease-range").oninput = () => ($("ease-num").value = $("ease-range").value);
  $("ease-range").onchange = () => sendProfile({ ease_s: num("ease-range") }, `ease ${num("ease-range")} s`);
  $("ease-num").onchange = () => { $("ease-range").value = $("ease-num").value; sendProfile({ ease_s: num("ease-num") }); };
  for (const [id, key, parse] of [["pf-kind", "kind", String], ["pf-curve", "curve", String], ["pf-ease", "ease_s", parseFloat],
    ["pf-rate", "rate_hz", parseFloat], ["pf-follow", "follow_acc", (v) => parseInt(v, 10)]]) {
    $(id).onchange = () => sendProfile({ [key]: parse($(id).value) });
  }
  $("pf-acc").onchange = () => setAcc(int("pf-acc"));
  const PRESETS = {
    snappy: { profile: { kind: "board", acc: 240 } },
    balanced: { profile: { kind: "scurve", curve: "smoothstep", ease_s: 0.5, rate_hz: 50, follow_acc: 240 } },
    smooth: { profile: { kind: "scurve", curve: "quintic", ease_s: 1.2, rate_hz: 50, follow_acc: 220 } },
  };
  for (const b of $$("[data-preset]")) {
    b.onclick = () => {
      sendProfile(PRESETS[b.dataset.preset].profile, `${b.textContent} preset`);
    };
  }

  // graph options
  for (const b of $$("#speed-src button")) {
    b.onclick = () => { S.speedSrc = b.dataset.src; $$("#speed-src button").forEach((x) => x.classList.toggle("on", x === b)); };
  }
  $("g-cmd").onchange = () => (S.showCmd = $("g-cmd").checked);
  for (const b of $$("#poll-ms button")) {
    b.onclick = () => act("poll_period", { ms: Number(b.dataset.ms) }, $("tune-msg"), `sampling every ${b.dataset.ms} ms`);
  }

  // PID (firmware V1.0.8+)
  for (const b of $$("#pid-loop button")) {
    b.onclick = () => { S.pidLoop = b.dataset.loop; $$("#pid-loop button").forEach((x) => x.classList.toggle("on", x === b)); };
  }
  $("pid-defaults").onclick = () => {
    const d = S.st.pid_defaults[S.pidLoop];
    for (const k of ["kp", "ki", "kd", "kv"]) $(`pid-${k}`).value = d[k];
    say($("pid-msg"), `${S.pidLoop} factory defaults filled in: Write sends them`);
  };
  $("pid-read").onclick = async () => {
    const r = await api("read_pid", { loop: S.pidLoop });
    say($("pid-msg"), r.ok ? `${S.pidLoop} raw: Kp Ki ${r.pid.kp_ki ?? "no reply"} · Kd Kv ${r.pid.kd_kv ?? "no reply"}` : r.error, r.ok);
  };
  $("pid-write").onclick = () => {
    const g = {};
    for (const k of ["kp", "ki", "kd", "kv"]) if ($(`pid-${k}`).value !== "") g[k] = parseInt($(`pid-${k}`).value, 10);
    const text = Object.entries(g).map(([k, v]) => `${k} ${v}`).join(", ");
    if (confirm(`Write the ${S.pidLoop} PID gains (${text}) to board ${S.st.can_id}? They are saved on the board.`)) {
      act("pid", { loop: S.pidLoop, ...g }, $("pid-msg"));
    }
  };
  for (const b of $$("[data-set]")) {
    b.onclick = () => {
      const code = b.dataset.set, value = $(`set-${code}`).value, info = S.st.settings[code];
      let warn = "";
      if (code === "8B") warn = "\n\nThe dashboard follows the board to its new id.";
      if (code === "82" && value !== "5") warn = "\n\nOnly the bus modes (3–5) take motion commands.";
      if (confirm(`Write ${info.name} = ${value} to board ${S.st.can_id}? It is saved on the board.${warn}`)) {
        act("setting", { code: `0x${code}`, value }, $("settings-msg"));
      }
    };
  }
  for (const b of $$("[data-action]")) {
    b.onclick = () => {
      const code = b.dataset.action;
      const text = { "3D": "Release the stall protection?", "41": "Restart the board (settings kept)?",
        "3F": "Factory reset? The CAN id goes back to 1, the work mode to CR_vFOC (a pulse mode) and every setting to the factory's." }[code];
      const ok = confirm(text);
      const fold = b.closest("details");   // Factory reset's Danger section folds away again, whatever the answer
      if (fold) fold.open = false;
      if (ok) act("setting", { code: `0x${code}` }, $("settings-msg"));
    };
  }
  $("raw-send").onclick = async () => {
    const r = await api("raw", { hex: $("raw-hex").value });
    say($("raw-msg"), r.ok ? `${r.sent} → ${r.reply === null ? "no reply" : r.reply}` : r.error, r.ok);
  };
  $("raw-hex").addEventListener("keydown", (e) => { if (e.key === "Enter") $("raw-send").click(); });
  $("log-polls").onchange = () => api("log_polls", { on: $("log-polls").checked });
  $("log-pause").onclick = () => { S.logPaused = !S.logPaused; $("log-pause").textContent = S.logPaused ? "Resume" : "Pause"; };
  $("log-clear").onclick = () => $("log-table").querySelector("tbody").replaceChildren();
}

const ping = new Worker("/ping.js");
ping.postMessage(TOKEN);
bind();
poll();
