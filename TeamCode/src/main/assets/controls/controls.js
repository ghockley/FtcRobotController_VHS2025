// Team 3861 Controls page: which button does what, per control map. Served by the Control Hub (port 10160)
// and, unchanged, by the laptop preview (tools/controls-preview). Page version below; the code version comes
// from the robot (or the preview).
"use strict";
const PAGE_VERSION = "1.0";

const BUTTON_NAMES = {
  a: "A", b: "B", x: "X", y: "Y", dpad_up: "D-pad up", dpad_down: "D-pad down", dpad_left: "D-pad left",
  dpad_right: "D-pad right", left_bumper: "LB", right_bumper: "RB", left_trigger: "LT", right_trigger: "RT",
  left_stick_button: "Left stick click", right_stick_button: "Right stick click", back: "Back",
  left_stick: "Left stick", right_stick: "Right stick"
};
const BUTTONS = ["a", "b", "x", "y", "dpad_up", "dpad_down", "dpad_left", "dpad_right", "left_bumper", "right_bumper",
  "left_trigger", "right_trigger", "left_stick_button", "right_stick_button", "back"];
const STICKS = ["left_stick", "right_stick"];
const FLYWHEEL_OPTIONS = [
  ["REAL_RPM", "Speed in real flywheel RPM (D-pad ±100, this robot's gearing)"],
  ["HOLD_CONTROL", "Full power below target, hold power above (battery-compensated)"],
  ["FIRE_WAITS", "Fire waits until within 500 RPM of target"]
];

// Drawing: where each input sits on the gamepad, and which side its label goes.
const SPOTS = {
  left_trigger: [372, 34, "L"], left_bumper: [372, 58, "L"], dpad_up: [372, 132, "L"], dpad_left: [350, 154, "L"],
  dpad_right: [394, 154, "L"], dpad_down: [372, 176, "L"], back: [420, 128, "L"], left_stick: [412, 222, "L"],
  left_stick_button: [412, 222, "L"],
  right_trigger: [528, 34, "R"], right_bumper: [528, 58, "R"], y: [528, 130, "R"], x: [504, 154, "R"],
  b: [552, 154, "R"], a: [528, 178, "R"], right_stick: [488, 222, "R"], right_stick_button: [488, 222, "R"]
};
const LEFT_ORDER = ["left_trigger", "left_bumper", "dpad_up", "dpad_left", "dpad_right", "dpad_down", "back", "left_stick", "left_stick_button"];
const RIGHT_ORDER = ["right_trigger", "right_bumper", "y", "x", "b", "a", "right_stick", "right_stick_button"];

let state = null;        // from /api/state
let selected = null;     // name of the map shown
let draft = null;        // the shown map (a copy; edits go here)
let dirty = false;
let live = { fresh: false, source: "", pads: {} };

const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
const svgEl = (tag, attrs) => { const e = document.createElementNS("http://www.w3.org/2000/svg", tag); for (const k in attrs) e.setAttribute(k, attrs[k]); return e; };
const clone = (o) => JSON.parse(JSON.stringify(o));

async function api(path, body) {
  const opts = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opts);
  const text = await r.text();
  let data = {};
  try { data = JSON.parse(text); } catch (e) { data = { error: text || r.statusText }; }
  if (!r.ok && !data.error) data.error = r.statusText;
  return data;
}

function say(text, isError) {
  const m = $("message");
  m.textContent = text;
  m.className = "message" + (isError ? " err" : "");
  if (!isError) setTimeout(() => { if (m.textContent === text) m.className = "message hidden"; }, 5000);
}

async function load(keepName) {
  state = await api("/api/state");
  if (state.error) { say("Couldn't read the maps: " + state.error, true); return; }
  $("version").textContent = "Controls page v" + PAGE_VERSION + " · code " + state.version;
  $("robot").textContent = "Robot: " + state.robot + " · build starts in " + state.buildDefault;
  const name = keepName && state.maps.some((m) => m.name === keepName) ? keepName : state.active;
  select(name);
}

function mapByName(name) { return state.maps.find((m) => m.name.toLowerCase() === String(name).toLowerCase()); }

function select(name) {
  if (dirty && draft && !confirm("Drop the unsaved changes to " + draft.name + "?")) return;
  selected = name;
  draft = clone(mapByName(name) || state.maps[0]);
  dirty = false;
  render();
}

function action(id) { return state.actions.find((a) => a.id === id); }
function binding(id) { return (draft.bind && draft.bind[id]) || "none"; }
function parse(b) { const m = /^([12]):(.+)$/.exec(b || ""); return m ? { pad: +m[1], name: m[2] } : null; }
function inputLabel(b) {
  if (b === "none") return "—";
  if (b === "always") return "Always on";
  const p = parse(b);
  return p ? "Gamepad " + p.pad + " · " + (BUTTON_NAMES[p.name] || p.name) : b;
}

// Same checks as ControlMap.errors() / conflicts() on the robot.
function problems() {
  const errors = [], shared = {};
  if (!draft.name || !draft.name.trim()) errors.push("The map has no name.");
  for (const a of state.actions) {
    const b = binding(a.id);
    if (b === "none") continue;
    if (b === "always") { if (a.kind !== "hold") errors.push(a.label + ": only a hold action can be always on."); continue; }
    const p = parse(b);
    if (!p || (!BUTTONS.includes(p.name) && !STICKS.includes(p.name))) { errors.push(a.label + ": not a gamepad input."); continue; }
    const stick = STICKS.includes(p.name);
    if (a.kind === "stick" && !stick) errors.push(a.label + " needs a stick.");
    if (a.kind !== "stick" && stick) errors.push(a.label + " needs a button or trigger, not a stick.");
    (shared[b] = shared[b] || []).push(a.short || a.label);
  }
  if (binding("drive") === "none") errors.push("Drive needs a stick.");
  if (binding("turn") === "none") errors.push("Turn needs a stick.");
  const s = draft.settings || {};
  if (!(s.rampUpMs >= 0 && s.rampUpMs <= 800 && s.rampDownMs >= 0 && s.rampDownMs <= 800)) errors.push("Ramps must be 0 to 800 ms.");
  const conflicts = Object.keys(shared).filter((k) => shared[k].length > 1).map((k) => ({ input: k, names: shared[k] }));
  return { errors, conflicts };
}

function usesPad(pad) { return state.actions.some((a) => { const p = parse(binding(a.id)); return p && p.pad === pad; }); }

function render() {
  // map tabs
  const bar = $("maps");
  bar.innerHTML = "";
  for (const m of state.maps) {
    const t = el("button", "tab" + (m.name === selected ? " sel" : ""));
    if (m.name === state.active) t.append(el("span", "star", "● "));
    t.append(m.name + (m.builtIn ? "" : " ✎"));
    t.title = m.name === state.active ? "In use on this robot" : (m.builtIn ? "Built in" : "Made on this robot");
    t.onclick = () => select(m.name);
    bar.append(t);
  }
  const builtIn = !!draft.builtIn;
  $("mapName").textContent = draft.name + (dirty ? " (not saved)" : "");
  const tags = $("mapTags");
  tags.innerHTML = "";
  if (draft.name === state.active) tags.append(el("span", "tag active", "in use on this robot"));
  tags.append(el("span", "tag", builtIn ? "built in: copy it to change it" : "made on this robot"));
  tags.append(el("span", "tag", usesPad(2) ? "2 controllers" : "1 controller"));
  $("mapAbout").textContent = draft.about || "";
  $("saveBtn").classList.toggle("hidden", builtIn);
  $("saveBtn").disabled = !dirty;
  $("deleteBtn").classList.toggle("hidden", builtIn);
  $("useBtn").disabled = draft.name === state.active || dirty;

  const pr = problems();
  const box = $("problems");
  box.innerHTML = "";
  for (const e of pr.errors) box.append(el("div", "problem err", "⚠ " + e));
  for (const c of pr.conflicts) box.append(el("div", "problem warn", "Shared button: " + inputLabel(c.input) + " does " + c.names.join(" and ")));
  if (pr.errors.length) $("saveBtn").disabled = true;

  renderPads(pr);
  renderTable(pr);
  renderSettings(builtIn);
}

function renderPads(pr) {
  const wrap = $("pads");
  wrap.innerHTML = "";
  const conflictInputs = new Set(pr.conflicts.map((c) => c.input));
  for (const pad of [1, 2]) {
    if (pad === 2 && !usesPad(2)) continue;
    const box = el("div", "pad");
    box.append(el("h3", "", "Gamepad " + pad + (pad === 1 && !usesPad(2) ? " (the only one)" : pad === 1 ? " (driver)" : " (operator)")));
    box.append(drawPad(pad, conflictInputs));
    wrap.append(box);
  }
}

function namesOn(pad, input) {
  const out = [];
  for (const a of state.actions) if (binding(a.id) === pad + ":" + input) out.push(a.short || a.label);
  return out;
}

function pressed(pad, input) {
  const p = live.fresh && live.pads[pad];
  if (!p) return false;
  if (STICKS.includes(input)) { const v = p[input] || [0, 0]; return Math.hypot(v[0], v[1]) > 0.15; }
  return (p[input] || 0) > 0.25;
}

function drawPad(pad, conflictInputs) {
  const svg = svgEl("svg", { viewBox: "0 0 900 380", role: "img", "aria-label": "Gamepad " + pad });
  svg.append(svgEl("path", { class: "body", d: "M330 82 Q450 62 570 82 Q622 92 640 150 L668 300 Q676 352 630 356 Q598 358 578 322 L548 268 L352 268 L322 322 Q302 358 270 356 Q224 352 232 300 L260 150 Q278 92 330 82 Z" }));
  const hot = (name) => pressed(pad, name) ? " hot" : "";
  svg.append(svgEl("rect", { class: "ctl" + hot("left_trigger"), x: 342, y: 24, width: 60, height: 20, rx: 6 }));
  svg.append(svgEl("rect", { class: "ctl" + hot("left_bumper"), x: 342, y: 50, width: 60, height: 16, rx: 6 }));
  svg.append(svgEl("rect", { class: "ctl" + hot("right_trigger"), x: 498, y: 24, width: 60, height: 20, rx: 6 }));
  svg.append(svgEl("rect", { class: "ctl" + hot("right_bumper"), x: 498, y: 50, width: 60, height: 16, rx: 6 }));
  for (const d of ["dpad_up", "dpad_down", "dpad_left", "dpad_right"]) {
    const [x, y] = SPOTS[d];
    svg.append(svgEl("rect", { class: "ctl" + hot(d), x: x - 11, y: y - 11, width: 22, height: 22, rx: 4 }));
  }
  for (const b of ["a", "b", "x", "y"]) {
    const [x, y] = SPOTS[b];
    svg.append(svgEl("circle", { class: "ctl" + hot(b), cx: x, cy: y, r: 12 }));
    const t = svgEl("text", { x: x, y: y + 4, "text-anchor": "middle", "font-size": 11, "font-weight": 700, fill: "#475467" });
    t.textContent = b.toUpperCase();
    svg.append(t);
  }
  svg.append(svgEl("rect", { class: "ctl" + hot("back"), x: 408, y: 120, width: 26, height: 14, rx: 7 }));
  svg.append(svgEl("rect", { class: "ctl reserved", x: 466, y: 120, width: 26, height: 14, rx: 7 }));
  const st = svgEl("text", { x: 479, y: 150, "text-anchor": "middle", "font-size": 9, fill: "#98a2b3" });
  st.textContent = "Start (DS)";
  svg.append(st);
  for (const s of ["left_stick", "right_stick"]) {
    const [x, y] = SPOTS[s];
    const click = s + "_button";
    svg.append(svgEl("circle", { class: "ctl" + (pressed(pad, click) ? " hot" : ""), cx: x, cy: y, r: 28 }));
    const p = live.fresh && live.pads[pad] && live.pads[pad][s];
    const dx = p ? p[0] * 14 : 0, dy = p ? p[1] * 14 : 0;
    svg.append(svgEl("circle", { class: pressed(pad, s) ? "ctl hot" : "stickdot", cx: x + dx, cy: y + dy, r: pressed(pad, s) ? 12 : 9 }));
  }
  // labels
  const place = (order, side) => {
    const step = 340 / order.length;
    order.forEach((input, i) => {
      const y = 22 + step * i + step / 2;
      const lx = side === "L" ? 8 : 662, w = 230, h = 28;
      const names = namesOn(pad, input);
      const key = pad + ":" + input;
      const cls = "lbl" + (names.length ? " used" : " unused") + (conflictInputs.has(key) ? " conflict" : "") + (pressed(pad, input) ? " hot" : "");
      const g = svgEl("g", { class: cls });
      const [sx, sy] = SPOTS[input];
      const ex = side === "L" ? lx + w : lx;
      g.append(svgEl("path", { class: "lead", d: `M${ex} ${y} L${side === "L" ? ex + 20 : ex - 20} ${y} L${sx} ${sy}` }));
      g.append(svgEl("rect", { x: lx, y: y - h / 2, width: w, height: h, rx: 6 }));
      const k = svgEl("text", { class: "key", x: lx + 8, y: y + 5 });
      k.textContent = BUTTON_NAMES[input].replace("D-pad ", "◆ ").replace(" stick click", " click").replace(" stick", " stick");
      g.append(k);
      const t = svgEl("text", { x: lx + 92, y: y + 5 });
      t.textContent = names.length ? names.join(" + ") : "—";
      g.append(t);
      svg.append(g);
    });
  };
  place(LEFT_ORDER, "L");
  place(RIGHT_ORDER, "R");
  return svg;
}

function optionsFor(a) {
  const opts = [["none", "—  (not used)"]];
  if (a.kind === "hold") opts.push(["always", "Always on"]);
  for (const pad of [1, 2]) for (const n of (a.kind === "stick" ? STICKS : BUTTONS)) opts.push([pad + ":" + n, "Gamepad " + pad + " · " + BUTTON_NAMES[n]]);
  return opts;
}

function isPressed(b) {
  if (b === "always") return true;
  const p = parse(b);
  return p ? pressed(p.pad, p.name) : false;
}

function renderTable(pr) {
  const builtIn = !!draft.builtIn;
  const conflictInputs = new Set(pr.conflicts.map((c) => c.input));
  const t = el("table");
  let group = null;
  for (const a of state.actions) {
    if (a.group !== group) {
      group = a.group;
      const hr = el("tr");
      hr.append(el("th", "", group));
      hr.append(el("th", "", "Button"));
      t.append(hr);
    }
    const b = binding(a.id);
    const tr = el("tr", (isPressed(b) ? "hot" : "") + (conflictInputs.has(b) ? " conflict" : ""));
    tr.dataset.action = a.id;
    const name = el("td");
    name.append(a.label + " ");
    name.append(el("span", "kind", a.kind === "toggle" ? "press to switch" : a.kind === "press" ? "press" : a.kind === "hold" ? "hold" : "stick"));
    tr.append(name);
    const cell = el("td");
    const sel = el("select");
    for (const [v, label] of optionsFor(a)) { const o = el("option", "", label); o.value = v; if (v === b) o.selected = true; sel.append(o); }
    sel.disabled = builtIn;
    sel.onchange = () => { draft.bind[a.id] = sel.value; dirty = true; render(); };
    cell.append(sel);
    tr.append(cell);
    t.append(tr);
  }
  const box = $("table");
  box.innerHTML = "";
  box.append(t);
}

function renderSettings(builtIn) {
  const s = draft.settings = draft.settings || { rampUpMs: 400, rampDownMs: 200, flywheel: [] };
  s.flywheel = s.flywheel || [];
  const box = $("settings");
  box.innerHTML = "";
  box.append(el("h3", "", "How the robot behaves with this map"));
  const num = (label, key) => {
    const l = el("label", "", label);
    const i = el("input");
    i.type = "number"; i.min = 0; i.max = 800; i.step = 1; i.value = s[key]; i.disabled = builtIn;
    i.onchange = () => { s[key] = Math.round(+i.value); dirty = true; render(); };
    l.append(i, " ms");
    box.append(l);
  };
  num("Drive ramp up (stopped to full)", "rampUpMs");
  num("Drive ramp down (full to stopped)", "rampDownMs");
  box.append(el("p", "note", "Starting ramps. The Ramp slower/faster buttons still change them while driving; anti-slip makes them gentler (at least 600 / 400 ms) while it's on."));
  box.append(el("h3", "", "Flywheel"));
  for (const [key, label] of FLYWHEEL_OPTIONS) {
    const l = el("label");
    const c = el("input");
    c.type = "checkbox"; c.checked = s.flywheel.includes(key); c.disabled = builtIn;
    c.onchange = () => { s.flywheel = s.flywheel.filter((k) => k !== key); if (c.checked) s.flywheel.push(key); dirty = true; render(); };
    l.append(c, label);
    box.append(l);
  }
  box.append(el("p", "note", "All off = the original flywheel (power %, D-pad ±1%). The flywheel failsafes stay on in every mode."));
}

// ---------------- buttons ----------------

$("copyBtn").onclick = () => { $("copyRow").classList.remove("hidden"); $("copyName").value = draft.name + " copy"; $("copyName").focus(); };
$("copyCancel").onclick = () => $("copyRow").classList.add("hidden");
$("copyOk").onclick = async () => {
  const copy = clone(draft);
  copy.name = $("copyName").value.trim();
  delete copy.builtIn;
  copy.about = "Copy of " + draft.name + ". " + (draft.about || "");
  const r = await api("/api/save", copy);
  if (r.error) return say(r.error, true);
  $("copyRow").classList.add("hidden");
  dirty = false;
  await load(copy.name);
  say("Made " + copy.name + ". Change the buttons below, then Save.");
};
$("saveBtn").onclick = async () => {
  const r = await api("/api/save", draft);
  if (r.error) return say(r.error, true);
  dirty = false;
  await load(draft.name);
  say("Saved " + draft.name + (draft.name === state.active ? ". TeleOp uses it from its next INIT." : "."));
};
$("deleteBtn").onclick = async () => {
  if (!confirm("Delete " + draft.name + " from this robot?")) return;
  const r = await api("/api/delete", { name: draft.name });
  if (r.error) return say(r.error, true);
  dirty = false;
  await load();
  say("Deleted.");
};
$("useBtn").onclick = async () => {
  const r = await api("/api/active", { name: draft.name });
  if (r.error) return say(r.error, true);
  await load(draft.name);
  say(draft.name + " is now in use on this robot. TeleOp picks it up at its next INIT.");
};
$("exportBtn").onclick = () => {
  const out = clone(draft);
  delete out.builtIn;
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([JSON.stringify(out, null, 2)], { type: "application/json" }));
  a.download = "controls-" + out.name.replace(/[^A-Za-z0-9_-]+/g, "_") + ".json";
  a.click();
};
$("importFile").onchange = async (ev) => {
  const f = ev.target.files[0];
  ev.target.value = "";
  if (!f) return;
  let m;
  try { m = JSON.parse(await f.text()); } catch (e) { return say("Not a control map file.", true); }
  delete m.builtIn;
  if (state.maps.some((x) => x.builtIn && x.name.toLowerCase() === String(m.name).toLowerCase())) m.name = m.name + " (imported)";
  const r = await api("/api/save", m);
  if (r.error) return say(r.error, true);
  await load(m.name);
  say("Imported " + m.name + ".");
};

// ---------------- live buttons ----------------
// The robot sends its two gamepads while TeleOp or "Controls test" runs. Without that (or on the laptop
// preview), a controller plugged into this computer lights up the buttons instead.

function browserPads() {
  const out = {};
  const list = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
  list.slice(0, 2).forEach((g, i) => {
    const b = (n) => (g.buttons[n] ? g.buttons[n].value : 0);
    out[i + 1] = {
      left_stick: [g.axes[0] || 0, g.axes[1] || 0], right_stick: [g.axes[2] || 0, g.axes[3] || 0],
      a: b(0), b: b(1), x: b(2), y: b(3), left_bumper: b(4), right_bumper: b(5), left_trigger: b(6), right_trigger: b(7),
      back: b(8), left_stick_button: b(10), right_stick_button: b(11), dpad_up: b(12), dpad_down: b(13), dpad_left: b(14), dpad_right: b(15)
    };
  });
  return { count: list.length, pads: out };
}

let lastLiveKey = "";
async function pollLive() {
  let robot = null;
  try { robot = await api("/api/live"); } catch (e) { robot = null; }
  const age = robot && robot.time ? Date.now() - robot.time : Infinity;
  if (robot && robot.pads && age < 2000 && robot.opMode) {
    live = { fresh: true, source: "robot: " + robot.opMode, pads: robot.pads };
  } else {
    const bp = browserPads();
    live = bp.count ? { fresh: true, source: "controller on this computer", pads: bp.pads } : { fresh: false, source: "", pads: {} };
  }
  const badge = $("live");
  badge.textContent = live.fresh ? "Live: " + live.source : "Live: start \"Controls test\" or TeleOp, or plug a controller into this computer";
  badge.className = "badge " + (live.fresh ? "on" : "off");
  const key = JSON.stringify(live.pads);
  if (state && draft && key !== lastLiveKey && !document.activeElement.matches("select, input")) {
    lastLiveKey = key;
    render();
  }
}

load().then(() => setInterval(pollLive, 150));
