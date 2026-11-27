(() => {
    "use strict";

    const script = document.currentScript;
    const badge = document.createElement("div");
    badge.className = "team-autotune-version";
    badge.textContent = `3861 AutoTune ${script.dataset.version}`;
    document.body.append(badge);

    // Three Wheel Tuner moves between separate input screens. Keep their drafts
    // together for this browser tab and Control Hub.
    const storageKey = "team3861.autotune.three-wheel.distances.v1";
    const fieldsByScreen = new Map([
        ["Encoder Resolution Identification", new Map([["Distance", "push"]])],
        ["Physical Reference Measurements", new Map([
            ["Distance between left and right pods (inches)", "separation"],
            ["Strafe pod distance from robot center (inches)", "strafeOffset"],
        ])],
    ]);

    // Values from the BetaBot tape offsets in pedro/Constants.java, in inches.
    const betaBotDistances = { push: "48", separation: "5.71", strafeOffset: "7.19" };
    const inputsByForm = new WeakMap();
    let drafts = {};

    try {
        drafts = JSON.parse(sessionStorage.getItem(storageKey)) || {};
    } catch {
        // The current page can still remember values if storage is unavailable.
    }

    function remember() {
        try {
            sessionStorage.setItem(storageKey, JSON.stringify(drafts));
        } catch {
            // Keep the in-memory draft for this page.
        }
    }

    function restore(inputs) {
        for (const [input, key] of inputs) {
            if (typeof drafts[key] === "string") input.value = drafts[key];
        }
    }

    function connectForm(form) {
        const heading = form.closest("main")?.querySelector("h2")?.textContent?.trim();
        const fields = fieldsByScreen.get(heading);
        if (!fields) return;

        const inputs = new Map();
        for (const input of form.querySelectorAll('input[type="number"]')) {
            const label = input.closest("label")?.querySelector("span")?.textContent?.trim();
            const key = fields.get(label);
            if (key) inputs.set(input, key);
        }
        if (inputs.size !== fields.size) return;

        const previous = inputsByForm.get(form);
        if (previous && [...inputs.keys()].every((input) => previous.has(input))) return;
        inputsByForm.set(form, inputs);
        restore(inputs);

        let preset = form.querySelector(".team-autotune-preset");
        if (!preset) {
            preset = document.createElement("button");
            preset.type = "button";
            preset.className = "team-autotune-preset";
            preset.textContent = "Load BetaBot distances";
            preset.addEventListener("click", () => {
                drafts = { ...betaBotDistances };
                remember();
                restore(inputsByForm.get(form));
            });
            form.querySelector('button[type="submit"]').before(preset);
        }
    }

    const root = document.querySelector("#root");
    root.addEventListener("input", ({ target }) => {
        const key = inputsByForm.get(target.form)?.get(target);
        if (key) {
            drafts[key] = target.value;
            remember();
        }
    });

    function connectForms() {
        root.querySelectorAll("form").forEach(connectForm);
    }

    // The upstream tuner mounts and replaces forms as the robot advances.
    new MutationObserver(connectForms).observe(root, { childList: true, subtree: true });
    connectForms();
})();
