package org.firstinspires.ftc.teamcode.controls;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;

import org.firstinspires.ftc.teamcode.robot.FlywheelOptions;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * One control map: which button does what, plus how the robot behaves with it (ramps, flywheel options).
 * Stored as JSON: the built-in ones in {@code assets/controls/maps}, edited ones on each Control Hub.
 * A binding is "1:left_trigger" (gamepad 1, left trigger), "2:x", "1:left_stick", "none" or "always".
 */
public final class ControlMap {
    public static final String NONE = "none";
    public static final String ALWAYS = "always";

    /** Buttons and triggers a binding can use. Start and Guide stay with the Driver Station (gamepad pairing). */
    public static final List<String> BUTTONS = Arrays.asList(
            "a", "b", "x", "y", "dpad_up", "dpad_down", "dpad_left", "dpad_right",
            "left_bumper", "right_bumper", "left_trigger", "right_trigger",
            "left_stick_button", "right_stick_button", "back");
    public static final List<String> STICKS = Arrays.asList("left_stick", "right_stick");

    public String name;
    public String about = "";
    public Map<String, String> bind = new LinkedHashMap<>();
    public Settings settings = new Settings();
    /** Set on the built-in maps when they are loaded; they can be copied, not changed. */
    public transient boolean builtIn;

    public static final class Settings {
        public int rampUpMs = 400;
        public int rampDownMs = 200;
        /** FlywheelOptions.Option names that are on. */
        public List<String> flywheel = new ArrayList<>();
    }

    private static final Gson GSON = new GsonBuilder().setPrettyPrinting().disableHtmlEscaping().create();

    public static ControlMap fromJson(String json) {
        ControlMap map = GSON.fromJson(json, ControlMap.class);
        if (map == null) throw new IllegalArgumentException("empty map");
        if (map.bind == null) map.bind = new LinkedHashMap<>();
        if (map.settings == null) map.settings = new Settings();
        if (map.settings.flywheel == null) map.settings.flywheel = new ArrayList<>();
        if (map.about == null) map.about = "";
        return map;
    }

    public String toJson() {
        return GSON.toJson(this);
    }

    public String binding(ControlAction action) {
        String b = bind.get(action.id);
        return b == null ? NONE : b;
    }

    /** The flywheel options this map turns on. */
    public FlywheelOptions flywheelOptions() {
        FlywheelOptions options = new FlywheelOptions();
        for (String name : settings.flywheel) {
            try {
                options.set(FlywheelOptions.Option.valueOf(name), true);
            } catch (IllegalArgumentException ignored) {
                // an option this build doesn't have
            }
        }
        return options;
    }

    /** Problems that stop the map from being used: bad names, bad bindings, missing drive or turn. */
    public List<String> errors() {
        List<String> errors = new ArrayList<>();
        if (name == null || name.trim().isEmpty()) errors.add("The map has no name.");
        for (Map.Entry<String, String> e : bind.entrySet()) {
            ControlAction action = ControlAction.byId(e.getKey());
            if (action == null) {
                errors.add("Unknown action \"" + e.getKey() + "\".");
                continue;
            }
            String problem = bindingProblem(action, e.getValue());
            if (problem != null) errors.add(problem);
        }
        if (NONE.equals(binding(ControlAction.DRIVE))) errors.add("Drive needs a stick.");
        if (NONE.equals(binding(ControlAction.TURN))) errors.add("Turn needs a stick.");
        if (settings.rampUpMs < 0 || settings.rampUpMs > 800 || settings.rampDownMs < 0 || settings.rampDownMs > 800) {
            errors.add("Ramps must be 0 to 800 ms.");
        }
        return errors;
    }

    static String bindingProblem(ControlAction action, String binding) {
        if (binding == null || NONE.equals(binding)) return null;
        if (ALWAYS.equals(binding)) {
            return action.kind == ControlAction.Kind.HOLD ? null : action.id + ": only a hold action can be \"always\".";
        }
        Input input = Input.parse(binding);
        if (input == null) return action.id + ": \"" + binding + "\" is not a gamepad input.";
        boolean stick = STICKS.contains(input.name);
        if (action.kind == ControlAction.Kind.STICK && !stick) return action.id + " needs a stick.";
        if (action.kind != ControlAction.Kind.STICK && stick) return action.id + " needs a button or trigger, not a stick.";
        return null;
    }

    /** Inputs given to more than one action, e.g. "Gamepad 1 left_trigger: holdPosition, flywheel". */
    public List<String> conflicts() {
        Map<String, List<String>> users = new LinkedHashMap<>();
        for (ControlAction action : ControlAction.values()) {
            String b = binding(action);
            if (NONE.equals(b) || ALWAYS.equals(b)) continue;
            List<String> list = users.get(b);
            if (list == null) users.put(b, list = new ArrayList<>());
            list.add(action.id);
        }
        List<String> out = new ArrayList<>();
        for (Map.Entry<String, List<String>> e : users.entrySet()) {
            if (e.getValue().size() > 1) {
                Input input = Input.parse(e.getKey());
                out.add(String.format(Locale.ROOT, "Gamepad %d %s: %s", input == null ? 0 : input.pad,
                        input == null ? e.getKey() : input.name, joined(e.getValue())));
            }
        }
        return out;
    }

    // (String.join isn't on the Control Hub's Android 7)
    private static String joined(List<String> parts) {
        StringBuilder s = new StringBuilder();
        for (String p : parts) s.append(s.length() > 0 ? ", " : "").append(p);
        return s.toString();
    }

    /** Which gamepads the map uses (1, 2 or both). */
    public boolean usesPad(int pad) {
        for (ControlAction action : ControlAction.values()) {
            Input input = Input.parse(binding(action));
            if (input != null && input.pad == pad) return true;
        }
        return false;
    }

    /** "1:left_trigger" -> pad 1, input left_trigger. */
    public static final class Input {
        public final int pad;
        public final String name;

        Input(int pad, String name) {
            this.pad = pad;
            this.name = name;
        }

        public static Input parse(String binding) {
            if (binding == null || binding.length() < 3 || binding.charAt(1) != ':') return null;
            char p = binding.charAt(0);
            if (p != '1' && p != '2') return null;
            String name = binding.substring(2);
            if (!BUTTONS.contains(name) && !STICKS.contains(name)) return null;
            return new Input(p - '0', name);
        }
    }
}
