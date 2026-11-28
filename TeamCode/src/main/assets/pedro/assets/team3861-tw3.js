// Three Wheel Tuner (3 steps) page (user, Nov 27 2026). The robot sends each screen as an inputs request whose
// description starts with "team3861-tw3:" + JSON; this script shows those screens instead of Pedro's forms
// (Setup and the final results stay Pedro's own screens). Forward and Strafe are one test each, out and back:
// Start, move out, click Out (the page starts the way back for you), move back, click Back. Live numbers come
// from the robot's side feed on port 10159 while a measurement runs.
(() => {
    "use strict";

    const prefix = "team3861-tw3:";
    const root = document.getElementById("root");
    if (!root) return;
    const deck = document.createElement("main");
    deck.className = "three-wheel-deck tw3-deck";
    deck.hidden = true;
    root.before(deck);

    const labels = { SETUP: "Setup", FORWARD: "Forward", STRAFE: "Strafe", TURN: "Turn", RESULTS: "Results" };
    let page, request, socket, sending = false, direction = "normal", autoStart = false;
    let robotLog = [], live = null, liveTimer = null, liveFailures = 0;

    const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
    function button(text, action, primary = false) {
        const b = el("button", primary ? "three-wheel-primary" : "", text);
        b.type = "button";
        b.addEventListener("click", action);
        return b;
    }

    function send(type, values) {
        if (sending || socket?.readyState !== WebSocket.OPEN || !request) return;
        sending = true;
        socket.send(JSON.stringify({ type, requestId: request.requestId, ...(values && { values }) }));
        deck.querySelectorAll("button").forEach((b) => { b.disabled = true; });
    }
    function submit(action, extra = {}) {
        const all = { Action: action, ...extra }, answer = {};
        for (const f of request?.inputs?.fields || []) if (Object.hasOwn(all, f.name)) answer[f.id] = all[f.name];
        send("inputs", answer);
    }

    // ---- live numbers from the robot's side feed ----
    function startLive() {
        if (liveTimer) return;
        liveFailures = 0;
        const port = page?.livePort || 10159;
        liveTimer = setInterval(async () => {
            try {
                const r = await fetch(`http://${location.hostname}:${port}/live`, { cache: "no-store" });
                live = await r.json();
                liveFailures = 0;
            } catch { liveFailures++; live = null; }
            renderLive();
        }, 150);
    }
    function stopLive() { clearInterval(liveTimer); liveTimer = null; live = null; }

    // ---- packets ----
    const isTune = (ws) => new URL(ws.url).port === "12649" && new URL(ws.url).hostname === location.hostname;
    const clean = new WeakSet();
    const Base = window.WebSocket;
    window.WebSocket = class extends Base {
        constructor(...args) {
            super(...args);
            if (!isTune(this)) return;
            this.addEventListener("message", (e) => onPacket(this, e), { capture: true });
            this.addEventListener("close", () => {
                if (this !== socket || !page || page.phase === "complete") return;
                stopLive();
                page = { ...page, phase: "disconnected" };
                render();
            });
        }
    };

    function onPacket(connection, event) {
        if (clean.has(event)) return;
        let packet;
        try { packet = JSON.parse(event.data); } catch { return; }
        const d = packet.inputs?.description;
        if (typeof d === "string" && d.startsWith(prefix)) {
            const data = JSON.parse(d.slice(prefix.length));
            if (socket !== connection) direction = "normal";
            if (page?.step !== data.step) direction = "normal";
            socket = connection;
            page = data;
            if (Array.isArray(page.log)) robotLog = page.log;
            request = packet;
            sending = false;
            stopLive();
            packet.inputs.description = page.instruction || "";
            const copy = new MessageEvent("message", { data: JSON.stringify(packet) });
            clean.add(copy);
            event.stopImmediatePropagation();
            socket.dispatchEvent(copy);
            render();
            return;
        }
        if (socket !== connection || !page) return;
        sending = false;
        request = packet;
        if (packet.type === "confirm") {
            if (autoStart) {           // one Start: the robot's own ready screen is answered for you (and the way back starts by itself after Out)
                autoStart = false;
                send("confirm");
                page = { ...page, phase: "measuring", leg: / out$/.test(packet.title || "") ? "out" : /back to start$/.test(packet.title || "") ? "back" : "turn", title: packet.title };
            } else {
                page = { ...page, phase: "confirm", title: packet.title, message: packet.message };
            }
        } else if (packet.type === "opModeRunning") {
            const n = packet.name || "";
            page = { ...page, phase: "measuring", title: n, leg: / out$/.test(n) ? "out" : /back to start$/.test(n) ? "back" : "turn" };
            startLive();
        } else if (packet.type === "complete") {
            stopLive();
            page = { ...page, phase: "complete" };
        } else if (packet.type === "error") {
            stopLive();
            page = { ...page, phase: "error", instruction: packet.message };
        }
        render();
    }

    // ---- drawing ----
    function cards() {
        const nav = el("nav", "three-wheel-cards tw3-cards");
        const s = page.set || {};
        const done = { SETUP: !!page.set, FORWARD: !!s.FORWARD, STRAFE: !!s.STRAFE, TURN: !!s.TURN };
        const needs = { STRAFE: done.FORWARD ? "" : "Needs Forward", TURN: done.FORWARD && done.STRAFE ? "" : "Needs Forward and Strafe",
            RESULTS: done.TURN ? "" : "Needs all three" };
        for (const [key, label] of Object.entries(labels)) {
            const current = key === page.step;
            const card = button(label, () => submit(key));
            card.classList.add("three-wheel-step");
            card.dataset.state = current ? "current" : done[key] ? "saved" : "ready";
            card.disabled = page.phase !== "steps" || !!needs[key];
            card.append(el("small", "three-wheel-step-status", current ? "Current step" : done[key] ? "Saved" : needs[key] || "Ready"));
            const value = key === "SETUP" ? (page.set ? `${page.set.distance} in · ${page.set.turns} turns` : "") : s[key];
            if (value) card.append(el("span", "three-wheel-step-value", value));
            nav.append(card);
        }
        return nav;
    }

    // The robot drawing with direction arrows (user: the start of planned extensions). All three pods are drawn;
    // the arrows pick which way "out" is for Forward (up/down) and Strafe (left/right).
    function diagram(withPicker) {
        const side = page.step === "STRAFE";
        const d = el("div", "three-wheel-diagram");
        d.dataset.axis = side ? "strafe" : "forward";
        const body = el("div", "three-wheel-robot", page.step === "TURN" ? "⟲" : "Robot");
        for (const c of ["fl", "fr", "rl", "rr"]) body.append(el("span", "three-wheel-tire tire-" + c));
        for (const pod of ["left", "right", "center"]) body.append(el("span", "three-wheel-pod pod-" + pod));
        d.append(body);
        if (withPicker) {
            const names = side ? ["← Left", "Right →"] : ["↑ Forward", "↓ Backward"];
            for (const [i, value] of ["normal", "reverse"].entries()) {
                const b = button(names[i], () => { direction = value; render(); }, value === direction);
                b.classList.add("three-wheel-direction", "direction-" + value);
                b.setAttribute("aria-pressed", String(value === direction));
                d.append(b);
            }
        }
        if (page.step === "TURN") d.append(el("small", "tw3-turn-note", (page.set?.turns ?? 3) + " turns counterclockwise"));
        return d;
    }

    function work() {
        const box = el("section", "three-wheel-control tw3-work");
        const actions = el("div", "three-wheel-actions");
        const label = labels[page.step] || page.step;
        const dist = page.set?.distance ?? 48, turns = page.set?.turns ?? 3;
        const note = (t) => { if (t) box.append(el("p", "three-wheel-status", t)); };
        if (page.phase === "setup") {
            box.append(el("h2", "", "Setup"));
            note(page.instruction);
            const fields = request?.inputs?.fields || [];
            const byName = (start) => fields.find((f) => f.name.startsWith(start));
            const rows = [
                ["Encoders (motor port names)", [["Left pod encoder", "Left"], ["Right pod encoder", "Right"], ["Strafe pod encoder", "Strafe"]]],
                ["Moves", [["Push distance", "Push distance (in)"], ["Turns for the turn step", "Turns"]]],
                ["Your tape (inches from robot center)", [["Left pod Y", "Left pod Y (+ left)"], ["Right pod Y", "Right pod Y (- right)"], ["Strafe pod X", "Strafe pod X (- behind)"]]],
            ];
            const form = el("form", "tw3-setup");
            const inputs = [];
            for (const [title, items] of rows) {
                const row = el("fieldset", "tw3-setup-row");
                row.append(el("legend", "", title));
                for (const [start, short] of items) {
                    const f = byName(start);
                    if (!f) continue;
                    const lab = el("label", "", short);
                    const inp = document.createElement("input");
                    inp.type = f.type === "STRING" ? "text" : "number";
                    if (inp.type === "number") inp.step = "any";
                    inp.value = f.defaultValue ?? "";
                    inp.required = true;
                    inputs.push([f, inp]);
                    lab.append(inp);
                    row.append(lab);
                }
                form.append(row);
            }
            form.addEventListener("submit", (e) => {
                e.preventDefault();
                const answer = {};
                for (const [f, inp] of inputs) answer[f.id] = f.type === "STRING" ? inp.value.trim() : Number(inp.value);
                send("inputs", answer);
            });
            const go = el("button", "three-wheel-primary", "Continue");
            go.type = "submit";
            form.append(go);
            box.append(form);
            box.append(actions);
            return box;
        }
        if (page.phase === "steps") {
            box.append(el("h2", "", "Next: " + label));
            note(page.instruction);
            actions.append(button(page.step === "RESULTS" ? "Show Pedro's numbers" : "Do " + label, () => submit(page.step), true));
        } else if (page.phase === "prepare") {
            box.append(el("h2", "", label));
            note(page.instruction);
            if (page.step === "TURN") {
                box.append(el("p", "", `Turn the robot ${turns} full turns counterclockwise, stop on your mark, then click Stop.`));
                actions.append(button("Start", () => { autoStart = true; submit("start"); }, true));
            } else {
                box.append(el("p", "", `Pick which way "out" is. Press Start, move ${dist} in out and click Out, then move back to the start mark and click Back.`));
                actions.append(button("Start", () => { autoStart = true; submit("start", { Direction: direction }); }, true));
            }
            actions.append(button("Choose another step", () => submit("back", { Direction: direction })));
        } else if (page.phase === "confirm") {
            box.append(el("h2", "", page.title || label));
            box.append(el("p", "", page.message || ""));
            actions.append(button("Start", () => send("confirm"), true));
        } else if (page.phase === "measuring") {
            const side = page.step === "STRAFE";
            const way = direction === "reverse" ? (side ? "right" : "backward") : (side ? "left" : "forward");
            if (page.leg === "out") {
                box.append(el("h2", "", `${label}: move ${way} ${dist} in`));
                actions.append(button("Out", () => { autoStart = true; send("stopOpMode"); }, true));
            } else if (page.leg === "back") {
                box.append(el("h2", "", `${label}: move back to the start mark`));
                actions.append(button("Back", () => send("stopOpMode"), true));
            } else {
                box.append(el("h2", "", `Turn ${turns} full turns counterclockwise`));
                actions.append(button("Stop", () => send("stopOpMode"), true));
            }
            box.append(el("div", "tw3-live", "Waiting for live numbers…"));
        } else if (page.phase === "review") {
            box.append(el("h2", "", "Review " + label));
            box.append(el("p", "three-wheel-reading", page.pending?.summary || ""));
            const ul = el("ul", "tw3-checks");
            for (const c of page.pending?.checks || []) ul.append(el("li", "", c));
            box.append(ul);
            actions.append(button("Save", () => submit("save"), true));
            actions.append(button("Redo", () => submit("restart")));
            actions.append(button("Don't save", () => submit("back")));
        } else if (page.phase === "complete") {
            box.append(el("h2", "", "Pedro's numbers"));
            box.append(el("p", "", "Below: stock Pedro Pathing code and the plain values, ready to share. The full report is saved on the Control Hub in FIRST/team3861."));
            const a = el("a", "three-wheel-primary tw3-download", "Download the report (.txt)");
            a.href = `http://${location.hostname}:${page.livePort || 10159}/results.txt`;
            actions.append(a);
        } else {
            box.append(el("h2", "", page.phase === "disconnected" ? "Connection interrupted" : "Measurement stopped"));
            note(page.phase === "error" ? page.instruction : "Reopen the tuner to continue; saved steps are kept.");
            actions.append(button("Tune menu", () => location.assign("/"), true));
        }
        box.append(actions);
        return box;
    }

    function renderLive() {
        const box = deck.querySelector(".tw3-live");
        if (!box) return;
        if (!live) { box.textContent = liveFailures > 10 ? "No live numbers from the robot (port 10159)." : "Waiting for live numbers…"; return; }
        if (!live.active) { box.textContent = "Starting…"; return; }
        const c = live.counts || [0, 0, 0];
        const f = (v, d = 1) => (v >= 0 ? "+" : "") + v.toFixed(d);
        let t = `Pod counts  L ${c[0]}   R ${c[1]}   S ${c[2]}`;
        if (live.x != null) {
            t += `\nx ${f(live.x, 2)} in   y ${f(live.y, 2)} in${live.strafeCalibrated ? "" : " (strafe not calibrated yet)"}   heading ${f(live.heading)}°`;
            if (page.leg === "turn") t += `   (${(live.heading / 360).toFixed(2)} turns, using your tape spacing)`;
        }
        box.textContent = t;
    }

    function logBox() {
        const box = el("section", "three-wheel-robot-log");
        box.append(el("h3", "", "Robot log"));
        const pre = el("pre", "", robotLog.length ? robotLog.join(String.fromCharCode(10)) : "Nothing logged since the robot app started.");
        box.append(pre);
        requestAnimationFrame(() => { pre.scrollTop = pre.scrollHeight; });
        return box;
    }

    function render() {
        if (!page) return;
        deck.hidden = false;
        deck.replaceChildren();
        const header = el("header", "three-wheel-header");
        header.append(el("h1", "", "Three Wheel Tuner (3 steps)"));
        const h = el("div", "three-wheel-actions");
        if (page.phase === "steps") h.append(button("Setup", () => submit("SETUP")));
        h.append(button("Tune menu", () => location.assign("/")));
        header.append(h);
        deck.append(header, cards());
        const native = page.phase === "complete";
        root.classList.toggle("three-wheel-native-hidden", !native);
        const w = el("div", "three-wheel-work");
        w.append(work(), diagram(page.phase === "prepare" && page.step !== "TURN"));
        deck.append(w, logBox());
        renderLive();
    }
})();
