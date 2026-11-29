package org.firstinspires.ftc.teamcode.controls;

/**
 * Everything a driver can do in TeleOp. A control map gives each one a physical button (or none).
 * The ids match {@code assets/controls/actions.json}, which the Controls page shows (a test checks they agree).
 *
 * <p>The robot code still reads two pads: the "driver" pad (drive, hold, ramps, speed) and the "operator" pad
 * (intake, flywheel, fire, flower, aim), with the same buttons as the Normal two-controller layout. The
 * {@link ControlEngine} fills those two pads from the real gamepads using the active map, so the drive,
 * shooter and intake code didn't change.
 */
public enum ControlAction {
    DRIVE("drive", Kind.STICK, Target.DRIVER_LEFT_STICK),
    TURN("turn", Kind.STICK, Target.DRIVER_RIGHT_STICK),
    SPEED_100("speed100", Kind.PRESS, Target.DRIVER_DPAD_UP),
    SPEED_75("speed75", Kind.PRESS, Target.DRIVER_DPAD_RIGHT),
    SPEED_50("speed50", Kind.PRESS, Target.DRIVER_DPAD_DOWN),
    SPEED_25("speed25", Kind.PRESS, Target.DRIVER_DPAD_LEFT),
    SPEED_FASTER("speedFaster", Kind.PRESS, Target.SPEED_STEP),
    SPEED_SLOWER("speedSlower", Kind.PRESS, Target.SPEED_STEP),
    HOLD_POSITION("holdPosition", Kind.HOLD, Target.DRIVER_LEFT_TRIGGER),
    TURN_HOLD("turnHold", Kind.HOLD, Target.DRIVER_RIGHT_TRIGGER),
    ANTI_SLIP("antiSlip", Kind.HOLD, Target.DRIVER_B),
    RAMP_SLOWER("rampSlower", Kind.PRESS, Target.DRIVER_LEFT_BUMPER),
    RAMP_FASTER("rampFaster", Kind.PRESS, Target.DRIVER_RIGHT_BUMPER),
    RAMP_DOWN_MODIFIER("rampDownModifier", Kind.HOLD, Target.DRIVER_X),
    AIM("aim", Kind.HOLD, Target.OPERATOR_Y),
    INTAKE("intake", Kind.HOLD, Target.OPERATOR_RIGHT_TRIGGER),
    INTAKE_REVERSE("intakeReverse", Kind.HOLD, Target.OPERATOR_RIGHT_BUMPER),
    IDLE_REVERSE_TOGGLE("idleReverseToggle", Kind.TOGGLE, Target.IDLE_REVERSE),
    FLYWHEEL("flywheel", Kind.HOLD, Target.OPERATOR_LEFT_TRIGGER),
    FIRE("fire", Kind.HOLD, Target.OPERATOR_X),
    FLYWHEEL_UP("flywheelUp", Kind.PRESS, Target.OPERATOR_DPAD_UP),
    FLYWHEEL_DOWN("flywheelDown", Kind.PRESS, Target.OPERATOR_DPAD_DOWN),
    FLOWER("flower", Kind.PRESS, Target.OPERATOR_A),
    CAPTURE("capture", Kind.PRESS, Target.DRIVER_BACK);

    /** STICK takes a stick; the others take a button or trigger (HOLD also takes "always"). */
    public enum Kind { STICK, HOLD, PRESS, TOGGLE }

    /** Where the action lands on the driver/operator pads the robot code reads (or engine state). */
    public enum Target {
        DRIVER_LEFT_STICK, DRIVER_RIGHT_STICK,
        DRIVER_DPAD_UP, DRIVER_DPAD_RIGHT, DRIVER_DPAD_DOWN, DRIVER_DPAD_LEFT,
        DRIVER_LEFT_TRIGGER, DRIVER_RIGHT_TRIGGER, DRIVER_B, DRIVER_X,
        DRIVER_LEFT_BUMPER, DRIVER_RIGHT_BUMPER, DRIVER_BACK,
        OPERATOR_RIGHT_TRIGGER, OPERATOR_RIGHT_BUMPER, OPERATOR_LEFT_TRIGGER, OPERATOR_X,
        OPERATOR_DPAD_UP, OPERATOR_DPAD_DOWN, OPERATOR_A, OPERATOR_Y,
        SPEED_STEP, IDLE_REVERSE
    }

    public final String id;
    public final Kind kind;
    public final Target target;

    ControlAction(String id, Kind kind, Target target) {
        this.id = id;
        this.kind = kind;
        this.target = target;
    }

    public static ControlAction byId(String id) {
        for (ControlAction a : values()) if (a.id.equals(id)) return a;
        return null;
    }
}
