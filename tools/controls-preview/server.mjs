// Laptop preview of the Controls page: the same page files as the robot (TeamCode/src/main/assets/controls),
// answering the same requests as ControlsServer.java, with maps saved to a file instead of a Control Hub.
// No robot needed. A controller plugged into this computer lights up the buttons on the page.
//
//   node tools/controls-preview/server.mjs [--port=8791] [--controls=normal|solo] [--store=<file>] [--host=127.0.0.1]
//   then open http://localhost:8791
import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import os from "node:os";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const repo = path.resolve(here, "..", "..");
const assets = path.join(repo, "TeamCode", "src", "main", "assets", "controls");
const args = Object.fromEntries(process.argv.slice(2).map((a) => a.replace(/^--/, "").split("=")));
const port = +(args.port || 8791);
const host = args.host || "127.0.0.1";
const buildDefault = (args.controls || "normal").toLowerCase();
const store = args.store || path.join(process.env.LOCALAPPDATA || os.homedir(), "team3861-controls-preview", "store.json");

// The version shown on the page: this checkout's commit (read from .git directly when git can't run).
function commit() {
  try { return execFileSync("git", ["-C", repo, "rev-parse", "--short", "HEAD"], { encoding: "utf8" }).trim(); } catch (e) { /* below */ }
  try {
    let git = path.join(repo, ".git");
    if (fs.statSync(git).isFile()) git = path.resolve(repo, fs.readFileSync(git, "utf8").replace(/^gitdir:\s*/, "").trim());   // worktree
    const common = fs.existsSync(path.join(git, "commondir"))
      ? path.resolve(git, fs.readFileSync(path.join(git, "commondir"), "utf8").trim()) : git;
    let head = fs.readFileSync(path.join(git, "HEAD"), "utf8").trim();
    if (head.startsWith("ref: ")) {
      const ref = head.slice(5);
      const loose = [git, common].map((d) => path.join(d, ref)).find((f) => fs.existsSync(f));
      if (loose) head = fs.readFileSync(loose, "utf8").trim();
      else head = (fs.readFileSync(path.join(common, "packed-refs"), "utf8").split("\n").find((l) => l.endsWith(" " + ref)) || "").split(" ")[0];
    }
    return head.slice(0, 7) || "unknown";
  } catch (e) { return "unknown"; }
}
const version = commit() + " (laptop preview)";

const readJson = (f) => JSON.parse(fs.readFileSync(f, "utf8"));
const actions = () => readJson(path.join(assets, "actions.json"));
function builtIns() {
  const dir = path.join(assets, "maps");
  const files = fs.readdirSync(dir).filter((f) => f.endsWith(".json")).sort();
  const order = ["normal.json", "solo.json"];
  files.sort((a, b) => (order.indexOf(a) + 1 || 99) - (order.indexOf(b) + 1 || 99) || a.localeCompare(b));
  return files.map((f) => ({ ...readJson(path.join(dir, f)), builtIn: true }));
}
if (!fs.existsSync(path.join(assets, "maps", buildDefault + ".json"))) {
  console.error(`--controls=${buildDefault}: no map ${buildDefault}.json in ${path.join(assets, "maps")}`);
  process.exit(1);
}
function readStore() { try { return readJson(store); } catch (e) { return { maps: [], active: null, activeBuild: null }; } }
function writeStore(s) { fs.mkdirSync(path.dirname(store), { recursive: true }); fs.writeFileSync(store, JSON.stringify(s, null, 2)); }

const BUTTONS = ["a", "b", "x", "y", "dpad_up", "dpad_down", "dpad_left", "dpad_right", "left_bumper", "right_bumper",
  "left_trigger", "right_trigger", "left_stick_button", "right_stick_button", "back"];
const STICKS = ["left_stick", "right_stick"];

// Same rules as ControlMap.errors() on the robot.
function errors(m) {
  const out = [];
  if (!m || typeof m !== "object") return ["Not a control map."];
  if (!m.name || !String(m.name).trim()) out.push("The map has no name.");
  const kinds = Object.fromEntries(actions().map((a) => [a.id, a.kind]));
  for (const [id, b] of Object.entries(m.bind || {})) {
    if (!kinds[id]) { out.push(`Unknown action "${id}".`); continue; }
    if (b === "none") continue;
    if (b === "always") { if (kinds[id] !== "hold") out.push(`${id}: only a hold action can be "always".`); continue; }
    const p = /^([12]):(.+)$/.exec(b || "");
    if (!p || (!BUTTONS.includes(p[2]) && !STICKS.includes(p[2]))) { out.push(`${id}: "${b}" is not a gamepad input.`); continue; }
    const stick = STICKS.includes(p[2]);
    if (kinds[id] === "stick" && !stick) out.push(`${id} needs a stick.`);
    if (kinds[id] !== "stick" && stick) out.push(`${id} needs a button or trigger, not a stick.`);
  }
  if (!m.bind || !m.bind.drive || m.bind.drive === "none") out.push("Drive needs a stick.");
  if (!m.bind || !m.bind.turn || m.bind.turn === "none") out.push("Turn needs a stick.");
  const s = m.settings || {};
  if (!(s.rampUpMs >= 0 && s.rampUpMs <= 800 && s.rampDownMs >= 0 && s.rampDownMs <= 800)) out.push("Ramps must be 0 to 800 ms.");
  return out;
}

const same = (a, b) => String(a).toLowerCase() === String(b).toLowerCase();
function all() { return [...builtIns(), ...readStore().maps.map((m) => ({ ...m, builtIn: false }))]; }
function active() {
  const s = readStore();
  const def = builtIns().find((m) => same(m.name, buildDefault)) || builtIns()[0];
  if (s.active && same(s.activeBuild, buildDefault)) {
    const m = all().find((x) => same(x.name, s.active));
    if (m && !errors(m).length) return m;
  }
  return def;
}

function handle(req, body) {
  const url = req.url.split("?")[0];
  if (req.method === "GET") {
    if (url === "/api/state") {
      const def = builtIns().find((m) => same(m.name, buildDefault)) || builtIns()[0];
      return [200, { robot: "no robot (laptop preview)", version, buildDefault: def.name, active: active().name, actions: actions(), maps: all() }];
    }
    if (url === "/api/live") return [200, { opMode: "", time: 0, pads: {} }];
  }
  if (req.method === "POST") {
    let data;
    try { data = JSON.parse(body || "{}"); } catch (e) { return [400, { error: "Not JSON." }]; }
    const s = readStore();
    if (url === "/api/save") {
      delete data.builtIn;
      const e = errors(data);
      if (e.length) return [400, { error: e[0] }];
      data.name = String(data.name).trim();
      const b = builtIns().find((m) => same(m.name, data.name));
      if (b) return [400, { error: `"${b.name}" is built in: save the copy under a new name.` }];
      const i = s.maps.findIndex((m) => same(m.name, data.name));
      if (i >= 0) s.maps[i] = data; else if (s.maps.length >= 20) return [400, { error: "Too many maps (20): delete one first." }]; else s.maps.push(data);
      writeStore(s);
      return [200, { ok: true }];
    }
    if (url === "/api/delete") {
      if (builtIns().some((m) => same(m.name, data.name))) return [400, { error: `"${data.name}" is built in and can't be deleted.` }];
      const before = s.maps.length;
      s.maps = s.maps.filter((m) => !same(m.name, data.name));
      if (s.maps.length === before) return [400, { error: `No map called "${data.name}".` }];
      if (same(s.active, data.name)) s.active = "";
      writeStore(s);
      return [200, { ok: true }];
    }
    if (url === "/api/active") {
      const m = all().find((x) => same(x.name, data.name));
      if (!m) return [400, { error: `No map called "${data.name}".` }];
      const e = errors(m);
      if (e.length) return [400, { error: e[0] }];
      s.active = m.name;
      s.activeBuild = buildDefault;
      writeStore(s);
      return [200, { ok: true }];
    }
  }
  return null;
}

const FILES = { "/": "index.html", "/index.html": "index.html", "/controls.js": "controls.js", "/controls.css": "controls.css" };
const TYPES = { html: "text/html; charset=utf-8", js: "application/javascript; charset=utf-8", css: "text/css; charset=utf-8" };

http.createServer((req, res) => {
  let body = "";
  req.on("data", (c) => { body += c; if (body.length > 1e6) req.destroy(); });
  req.on("end", () => {
    res.setHeader("Cache-Control", "no-store");
    const file = req.method === "GET" && FILES[req.url.split("?")[0]];
    if (file) {
      res.writeHead(200, { "Content-Type": TYPES[file.split(".").pop()] });
      return res.end(fs.readFileSync(path.join(assets, file)));
    }
    let out;
    try { out = handle(req, body); } catch (e) { out = [500, { error: String(e) }]; }
    if (!out) { res.writeHead(404, { "Content-Type": "text/plain" }); return res.end("Not found"); }
    res.writeHead(out[0], { "Content-Type": "application/json; charset=utf-8" });
    res.end(JSON.stringify(out[1]));
  });
}).listen(port, host, () => {
  console.log(`Controls preview ${version}: http://localhost:${port}  (build starts in ${buildDefault}; maps saved to ${store})`);
});
