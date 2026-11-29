package org.firstinspires.ftc.teamcode.controls;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.EnumMap;
import java.util.Locale;
import java.util.Map;

/**
 * Turns the real gamepads into the driver and operator pads the robot code reads, using one control map.
 * With the Normal map the two pads come out the same as gamepad 1 and gamepad 2 (a test checks this), so the
 * team TeleOp works as before. Call {@link #update} once per loop, then hand {@link #driver()} and
 * {@link #operator()} to the robot.
 */
public final class ControlEngine {
    /** A trigger counts as pressed above this when it drives a button (our TeleOp's trigger dead zone). */
    static final float TRIGGER_PRESSED = 0.25f;
    /** Speed steps for Speed +25% / -25%: the same four speeds as the D-pad presets. */
    static final double[] SPEEDS = {1.0, 0.75, 0.50, 0.25};

    private final ControlMap map;
    private final Gamepad driver = new Gamepad();
    private final Gamepad operator = new Gamepad();
    private final Map<ControlAction, Boolean> wasDown = new EnumMap<>(ControlAction.class);
    private boolean idleReverse;
    private int speedLevel;          // index into SPEEDS; the drive starts at 100%
    private ControlAction.Target speedPulse;   // the preset button sent for one loop after a speed step

    public ControlEngine(ControlMap map) {
        this.map = map;
    }

    public ControlMap map() { return map; }
    public Gamepad driver() { return driver; }
    public Gamepad operator() { return operator; }
    /** Intake idle reverse (Solomon's B toggle), off at start. */
    public boolean idleReverse() { return idleReverse; }
    public double speed() { return SPEEDS[speedLevel]; }

    public void update(Gamepad pad1, Gamepad pad2) {
        clear(driver);
        clear(operator);
        ControlAction.Target pulse = speedPulse;
        speedPulse = null;
        for (ControlAction action : ControlAction.values()) {
            String binding = map.binding(action);
            if (ControlMap.NONE.equals(binding)) continue;
            if (action.kind == ControlAction.Kind.STICK) {
                ControlMap.Input input = ControlMap.Input.parse(binding);
                if (input == null) continue;
                Gamepad pad = input.pad == 1 ? pad1 : pad2;
                if (pad == null) continue;
                boolean left = "left_stick".equals(input.name);
                float x = left ? pad.left_stick_x : pad.right_stick_x;
                float y = left ? pad.left_stick_y : pad.right_stick_y;
                if (action.target == ControlAction.Target.DRIVER_LEFT_STICK) {
                    driver.left_stick_x = x;
                    driver.left_stick_y = y;
                } else {
                    driver.right_stick_x = x;
                    driver.right_stick_y = y;
                }
                continue;
            }
            float value = ControlMap.ALWAYS.equals(binding) ? 1f : read(binding, pad1, pad2);
            boolean down = value > TRIGGER_PRESSED;
            boolean edge = down && !Boolean.TRUE.equals(wasDown.get(action));
            wasDown.put(action, down);
            switch (action.target) {
                case IDLE_REVERSE:
                    if (edge) idleReverse = !idleReverse;
                    break;
                case SPEED_STEP:
                    if (edge) {
                        int next = action == ControlAction.SPEED_FASTER ? speedLevel - 1 : speedLevel + 1;
                        next = Math.max(0, Math.min(SPEEDS.length - 1, next));
                        if (next != speedLevel) {
                            speedLevel = next;
                            speedPulse = presetFor(next);   // pressed on the next loop, released the one after
                        }
                    }
                    break;
                default:
                    if (edge) trackPreset(action);
                    write(action.target, value, down);
            }
        }
        if (pulse != null) write(pulse, 1f, true);
    }

    /** A D-pad speed preset also sets where the +25% / -25% steps start from. */
    private void trackPreset(ControlAction action) {
        switch (action) {
            case SPEED_100: speedLevel = 0; break;
            case SPEED_75: speedLevel = 1; break;
            case SPEED_50: speedLevel = 2; break;
            case SPEED_25: speedLevel = 3; break;
            default: break;
        }
    }

    private static ControlAction.Target presetFor(int level) {
        switch (level) {
            case 0: return ControlAction.Target.DRIVER_DPAD_UP;
            case 1: return ControlAction.Target.DRIVER_DPAD_RIGHT;
            case 2: return ControlAction.Target.DRIVER_DPAD_DOWN;
            default: return ControlAction.Target.DRIVER_DPAD_LEFT;
        }
    }

    /** Value of one input: 1 or 0 for buttons, 0..1 for triggers. */
    static float read(String binding, Gamepad pad1, Gamepad pad2) {
        ControlMap.Input input = ControlMap.Input.parse(binding);
        if (input == null) return 0f;
        Gamepad g = input.pad == 1 ? pad1 : pad2;
        if (g == null) return 0f;
        switch (input.name) {
            case "a": return g.a ? 1f : 0f;
            case "b": return g.b ? 1f : 0f;
            case "x": return g.x ? 1f : 0f;
            case "y": return g.y ? 1f : 0f;
            case "dpad_up": return g.dpad_up ? 1f : 0f;
            case "dpad_down": return g.dpad_down ? 1f : 0f;
            case "dpad_left": return g.dpad_left ? 1f : 0f;
            case "dpad_right": return g.dpad_right ? 1f : 0f;
            case "left_bumper": return g.left_bumper ? 1f : 0f;
            case "right_bumper": return g.right_bumper ? 1f : 0f;
            case "left_trigger": return g.left_trigger;
            case "right_trigger": return g.right_trigger;
            case "left_stick_button": return g.left_stick_button ? 1f : 0f;
            case "right_stick_button": return g.right_stick_button ? 1f : 0f;
            case "back": return g.back ? 1f : 0f;
            default: return 0f;
        }
    }

    /** Triggers get the analog value (so Normal matches the real trigger exactly); buttons get on/off. */
    private void write(ControlAction.Target target, float value, boolean down) {
        switch (target) {
            case DRIVER_DPAD_UP: driver.dpad_up |= down; break;
            case DRIVER_DPAD_RIGHT: driver.dpad_right |= down; break;
            case DRIVER_DPAD_DOWN: driver.dpad_down |= down; break;
            case DRIVER_DPAD_LEFT: driver.dpad_left |= down; break;
            case DRIVER_LEFT_TRIGGER: driver.left_trigger = Math.max(driver.left_trigger, value); break;
            case DRIVER_RIGHT_TRIGGER: driver.right_trigger = Math.max(driver.right_trigger, value); break;
            case DRIVER_B: driver.b |= down; break;
            case DRIVER_X: driver.x |= down; break;
            case DRIVER_LEFT_BUMPER: driver.left_bumper |= down; break;
            case DRIVER_RIGHT_BUMPER: driver.right_bumper |= down; break;
            case DRIVER_BACK: driver.back |= down; break;
            case OPERATOR_RIGHT_TRIGGER: operator.right_trigger = Math.max(operator.right_trigger, value); break;
            case OPERATOR_RIGHT_BUMPER: operator.right_bumper |= down; break;
            case OPERATOR_LEFT_TRIGGER: operator.left_trigger = Math.max(operator.left_trigger, value); break;
            case OPERATOR_X: operator.x |= down; break;
            case OPERATOR_DPAD_UP: operator.dpad_up |= down; break;
            case OPERATOR_DPAD_DOWN: operator.dpad_down |= down; break;
            case OPERATOR_A: operator.a |= down; break;
            case OPERATOR_Y: operator.y |= down; break;
            default: break;
        }
    }

    private static void clear(Gamepad g) {
        g.left_stick_x = g.left_stick_y = g.right_stick_x = g.right_stick_y = 0f;
        g.left_trigger = g.right_trigger = 0f;
        g.a = g.b = g.x = g.y = false;
        g.dpad_up = g.dpad_down = g.dpad_left = g.dpad_right = false;
        g.left_bumper = g.right_bumper = g.back = g.start = g.guide = false;
        g.left_stick_button = g.right_stick_button = false;
    }

    /** The two real gamepads as JSON for the Controls page's live view. */
    public static String liveJson(Gamepad pad1, Gamepad pad2, String opMode) {
        StringBuilder s = new StringBuilder("{\"opMode\":\"").append(opMode == null ? "" : opMode.replace("\"", "'"))
                .append("\",\"time\":").append(System.currentTimeMillis()).append(",\"pads\":{");
        Gamepad[] pads = {pad1, pad2};
        for (int i = 0; i < 2; i++) {
            Gamepad g = pads[i];
            if (i > 0) s.append(',');
            s.append('"').append(i + 1).append("\":{");
            if (g != null) {
                s.append(String.format(Locale.ROOT, "\"left_stick\":[%.2f,%.2f],\"right_stick\":[%.2f,%.2f]",
                        g.left_stick_x, g.left_stick_y, g.right_stick_x, g.right_stick_y));
                for (String b : ControlMap.BUTTONS) {
                    s.append(String.format(Locale.ROOT, ",\"%s\":%.2f", b, read((i + 1) + ":" + b, pad1, pad2)));
                }
            }
            s.append('}');
        }
        return s.append("}}").toString();
    }
}
