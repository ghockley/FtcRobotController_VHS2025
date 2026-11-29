package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose; // FIX: Correct Pedro 3 package path
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

/**
 * Implements a mecanum drive using Pedro Pathing's drive API.
 * This supports hybrid teleop and autonomous control safely.
 */
@SuppressWarnings("unused")
public class PedroPathingMecanumDrive implements IMecanumDrive {
    public static final String SUBSYSTEM_NAME = "PedroMecanumDrive";
    public static final double TURN_MAX_SPEED = 0.5;
    private static final String STOPPED = "Stopped";
    private static final int RAMP_STEP_MS = 200;
    private static final int MAX_RAMP_MS = 800;
    private static final double MAX_RAMP_STEP_SECONDS = 0.05;
    private static final double MANUAL_HOLD_RAMP_SECONDS = 0.25;
    private static final double TURN_HOLD_STICK_THRESHOLD = 0.05;
    private static final double TURN_HOLD_TRANSLATION_THRESHOLD = 0.01;
    private static final double TURN_HOLD_MAX_START_SPEED_INCHES_PER_SECOND = 1.0;
    private static final double TURN_HOLD_MAX_START_ANGULAR_SPEED = Math.toRadians(5);
    private static final double TURN_HOLD_SETTLE_SECONDS = 0.20;
    private static final double TURN_HOLD_TOLERANCE_INCHES = 0.25;
    private static final double TURN_HOLD_GAIN = 0.04;
    private static final double TURN_HOLD_MAX_CORRECTION = 0.12;
    // Anti-slip (hold gamepad 1 B): gentler ramps, and the drive command stops pushing
    // the wheels further while any wheel slips more than this fraction.
    static final double ANTI_SLIP_LIMIT = 0.15;
    // ...and by more than this many inches per second (percentages blow up near standstill).
    static final double ANTI_SLIP_MIN_SLIP_SPEED = 6.0;
    // While skidding against the motion, the braking command lets go by this much every loop.
    static final double ANTI_SLIP_SKID_RELEASE = 0.05;
    // Below these speeds the motion direction is unclear; the command's own direction is used.
    static final double ANTI_SLIP_MIN_MOTION_SPEED = 3.0;     // in/s
    static final double ANTI_SLIP_MIN_MOTION_TURN = 0.2;      // rad/s
    // While a wheel spins, the drive command eases off by this factor every loop.
    static final double ANTI_SLIP_SPIN_BACKOFF = 0.98;
    private static final int ANTI_SLIP_MIN_RAMP_UP_MS = 600;
    private static final int ANTI_SLIP_MIN_RAMP_DOWN_MS = 400;
    public static final String ANTI_SLIP_KEY = "Grip";
    private final Follower follower;
    private final boolean turnPositionHoldAvailable;
    private final TurnPositionHold turnPositionHold = new TurnPositionHold();
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    private final DButton holdButton = new DButton();
    private final DButton dpadUp = new DButton();
    private final DButton dpadRight = new DButton();
    private final DButton dpadDown = new DButton();
    private final DButton dpadLeft = new DButton();
    private final DButton rampSlower = new DButton();
    private final DButton rampFaster = new DButton();
    private final DButton antiSlipButton = new DButton();
    private double worstSlip = Double.NaN;
    private double worstSlipSpeed = Double.NaN;
    private String worstSlipWheel = "";
    private final double[] podMotion = new double[3];
    private final ElapsedTime driveTimer = new ElapsedTime();

    /**
     * Starting drive ramps for each control setup: time from stopped to full command (up) and from
     * full to stopped (down). The bumpers still change them while driving, and anti-slip (B) still
     * makes them gentler.
     */
    public enum RampSetup {
        NORMAL("Normal", 400, 200),
        // Solomon's One Controller TeleOp (Nov 28): ACCEL 5.0/s -> 0 to full in 0.2 s,
        // DECEL 6.0/s -> full to 0 in 1/6 s.
        SOLOMON("Solomon", 200, 167);

        public final String label;
        public final int upMs;
        public final int downMs;

        RampSetup(String label, int upMs, int downMs) {
            this.label = label;
            this.upMs = upMs;
            this.downMs = downMs;
        }
    }

    private double driveSpeedModifier = 1.0;
    private RampSetup rampSetup = RampSetup.NORMAL;
    private String rampLabel = RampSetup.NORMAL.label;
    private int rampUpTimeMs = RampSetup.NORMAL.upMs;
    private int rampDownTimeMs = RampSetup.NORMAL.downMs;
    private double forwardCommand;
    private double strafeCommand;
    private double turnCommand;
    private double appliedForward;
    private double appliedStrafe;
    private double appliedTurn;
    private double holdRampRemainingSeconds;
    private boolean initialized = false;
    private final boolean ROBOT_CENTRIC_DRIVE = true;

    public PedroPathingMecanumDrive(DcMotor frontLeft, DcMotor frontRight,
                                    DcMotor backLeft, DcMotor backRight, Follower follower,
                                    boolean turnPositionHoldAvailable) {
        this.follower = follower;
        this.turnPositionHoldAvailable = turnPositionHoldAvailable;
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
    }

    /** Sets the starting ramps for a control setup (call before START; the bumpers adjust from here). */
    public void setRampSetup(RampSetup setup) {
        rampSetup = setup;
        setRampTimes(setup.label, setup.upMs, setup.downMs);
    }

    /** Starting ramps from a control map (its name shows on the Drive line). */
    public void setRampTimes(String label, int upMs, int downMs) {
        rampLabel = label;
        rampUpTimeMs = Range.clip(upMs, 0, MAX_RAMP_MS);
        rampDownTimeMs = Range.clip(downMs, 0, MAX_RAMP_MS);
    }

    public RampSetup getRampSetup() { return rampSetup; }
    public int getRampUpTimeMs() { return rampUpTimeMs; }
    public int getRampDownTimeMs() { return rampDownTimeMs; }

    public DcMotor getFrontLeft() { return frontLeft; }
    public DcMotor getFrontRight() { return frontRight; }
    public DcMotor getBackLeft() { return backLeft; }
    public DcMotor getBackRight() { return backRight; }

    public Follower getFollower() { return follower; }

    public void init(TelemetryMirror telemetryMirror, Pose startingPose) {
        if (startingPose != null) {
            // FIX: Uses standard Pedro 3 positioning method
            follower.setPose(startingPose);
        }
        driveTimer.reset();
        this.initialized = true;
        telemetryMirror.addData(SUBSYSTEM_NAME, "Initialized");
    }

    public void run(Gamepad driveGamepad, TelemetryMirror telemetryMirror, Pose startingPose) {
        if (!initialized) {
            init(telemetryMirror, startingPose);
        }
        telemetryMirror.addData(SUBSYSTEM_NAME, "Running");

        follower.update();

        double driveSpeed = getDriveSpeed(driveGamepad);
        updateRampTime(driveGamepad);
        double loopSeconds = driveTimer.seconds();
        driveTimer.reset();

        holdButton.update(driveGamepad.left_trigger != 0);
        antiSlipButton.update(driveGamepad.b);
        boolean antiSlip = antiSlipButton.isHeld();
        int rampUpMs = antiSlip ? Math.max(rampUpTimeMs, ANTI_SLIP_MIN_RAMP_UP_MS) : rampUpTimeMs;
        int rampDownMs = antiSlip ? Math.max(rampDownTimeMs, ANTI_SLIP_MIN_RAMP_DOWN_MS) : rampDownTimeMs;
        String antiSlipStatus = antiSlip ? "on" : "off (hold B)";

        if (holdButton.isHeld()) {
            rampIntoManualHold(loopSeconds, telemetryMirror);
        } else {
            // Clamp the stick ramp so a stalled loop cannot jump directly to the target.
            double elapsedSeconds = Math.min(loopSeconds, MAX_RAMP_STEP_SECONDS);
            boolean turnHoldArmed = turnPositionHoldAvailable && driveGamepad.right_trigger > 0.5
                    && Math.hypot(driveGamepad.left_stick_x, driveGamepad.left_stick_y) <= TURN_HOLD_STICK_THRESHOLD;
            boolean turnRequested = Math.abs(driveGamepad.right_stick_x) > TURN_HOLD_STICK_THRESHOLD;
            double forwardTarget = turnHoldArmed ? 0.0 : -driveGamepad.left_stick_y * driveSpeed;
            double strafeTarget = turnHoldArmed ? 0.0 : -driveGamepad.left_stick_x * driveSpeed;
            double[] previous = {forwardCommand, strafeCommand, turnCommand};
            double forwardDelta = forwardTarget - forwardCommand;
            double strafeDelta = strafeTarget - strafeCommand;
            double fraction = stickRampFraction(forwardCommand, strafeCommand, forwardDelta,
                    strafeDelta, elapsedSeconds, rampUpMs, rampDownMs);
            forwardCommand += forwardDelta * fraction;
            strafeCommand += strafeDelta * fraction;
            // Ramp in units of full turn authority. The preset and turn ceiling are separate limits.
            double turnLimit = Math.min(driveSpeed, TURN_MAX_SPEED) / TURN_MAX_SPEED;
            double turnTarget = turnHoldArmed && !turnRequested ? 0.0 : -driveGamepad.right_stick_x * turnLimit;
            double turnDelta = turnTarget - turnCommand;
            turnCommand += turnDelta * stickRampFraction(turnCommand, 0.0, turnDelta, 0.0,
                    elapsedSeconds, rampUpMs, rampDownMs);
            turnCommand = Range.clip(turnCommand, -turnLimit, turnLimit);
            if (antiSlip) {
                double[] ramped = {forwardCommand, strafeCommand, turnCommand};
                String action = "ok";
                if (slipping(worstSlip, worstSlipSpeed)) {
                    double[] limited = applyAntiSlip(previous, ramped, worstSlip, podMotion);
                    forwardCommand = limited[0];
                    strafeCommand = limited[1];
                    turnCommand = limited[2];
                    action = worstSlip > 0 ? "ease" : "skid";
                    antiSlipStatus = String.format(Locale.ROOT, "%s %s%+.0f%%",
                            action, worstSlipWheel, 100 * worstSlip);
                }
                // One line per loop while B is held: what the driver asked for, what the ramp gave,
                // and what anti-slip sent, with the worst wheel's slip. Pull with the robot log.
                RobotLog.ii("BetaBotGrip", "%s worst=%s %+.0f%% %+.1fin/s move f=%+.1f l=%+.1f t=%+.2f"
                                + " target f=%+.2f s=%+.2f t=%+.2f ramped f=%+.2f s=%+.2f t=%+.2f"
                                + " sent f=%+.2f s=%+.2f t=%+.2f",
                        action, worstSlipWheel.isEmpty() ? "-" : worstSlipWheel,
                        Double.isFinite(worstSlip) ? 100 * worstSlip : 0.0,
                        Double.isFinite(worstSlipSpeed) ? worstSlipSpeed : 0.0,
                        podMotion[0], podMotion[1], podMotion[2],
                        forwardTarget, strafeTarget, turnTarget, ramped[0], ramped[1], ramped[2],
                        forwardCommand, strafeCommand, turnCommand);
            }
            driveWithTurnHold(turnHoldArmed, turnRequested, elapsedSeconds, telemetryMirror);
        }

        telemetryMirror.addData(ANTI_SLIP_KEY, antiSlipStatus);
        telemetryMirror.addData("Drive command limit", Math.round(driveSpeed * 100) + "%");
        String rampUp = formatRampTime(rampUpTimeMs);
        String rampDown = formatRampTime(rampDownTimeMs);
        telemetryMirror.addData("Drive ramp up (LB slower / RB faster)", rampUp);
        telemetryMirror.addData("Drive ramp down (hold X with LB/RB)", rampDown);
        telemetryMirror.addData("Drive", Math.round(driveSpeed * 100) + "% / up " + rampUp + " / down " + rampDown
                + " (" + rampLabel + ")");
    }

    static double stickRampFraction(double forward, double strafe, double forwardDelta, double strafeDelta,
                                    double elapsedSeconds, int rampUpMs, int rampDownMs) {
        double distance = Math.hypot(forwardDelta, strafeDelta);
        if (distance == 0.0) {
            return 1.0;
        }

        // The command magnitude decreases up to the closest point to zero, then increases.
        // Following the same line keeps forward and strafe coordinated during a reversal.
        double projection = -(forward * forwardDelta + strafe * strafeDelta) / distance;
        double slowingDistance = Range.clip(projection, 0.0, distance);
        double slowingSeconds = slowingDistance * rampDownMs / 1000.0;
        if (elapsedSeconds < slowingSeconds) {
            return elapsedSeconds * 1000.0 / rampDownMs / distance;
        }
        if (rampUpMs == 0) {
            return 1.0;
        }
        double speedingDistance = (elapsedSeconds - slowingSeconds) * 1000.0 / rampUpMs;
        return Math.min(1.0, (slowingDistance + speedingDistance) / distance);
    }

    /**
     * Latest wheel slip from the wheel encoders vs the odometry pods, for anti-slip.
     * slip: worst wheel's slip as a fraction of its ground speed, positive = wheelspin (wheel
     * faster than the ground), negative = skid (wheel slower); slipSpeed: the same in in/s.
     * forward/left/turn: robot motion measured by the pods (in/s, in/s, rad/s).
     */
    public void setWheelSlip(double slip, double slipSpeed, String wheel,
                             double forward, double left, double turn) {
        worstSlip = slip;
        worstSlipSpeed = slipSpeed;
        worstSlipWheel = wheel == null ? "" : wheel;
        podMotion[0] = forward;
        podMotion[1] = left;
        podMotion[2] = turn;
    }

    static boolean slipping(double slip, double slipSpeed) {
        return Double.isFinite(slip) && Math.abs(slip) > ANTI_SLIP_LIMIT
                && Double.isFinite(slipSpeed) && Math.abs(slipSpeed) > ANTI_SLIP_MIN_SLIP_SPEED;
    }

    /**
     * Anti-slip for one loop, along the robot's real direction of motion.
     * previous and next are {forward, strafe, turn} commands; motion is {forward in/s, left in/s,
     * turn rad/s} from the pods. Only the part of the command along the motion is changed:
     * - Wheelspin (slip > 0): that part may not grow, and eases off 2% per loop.
     * - Skid (slip < 0): that part may not drop; if it already pushes against the motion
     *   (braking or reversing), it lets go a little each loop, like ABS.
     */
    static double[] applyAntiSlip(double[] previous, double[] next, double slip, double[] motion) {
        double[] out = next.clone();
        if (!Double.isFinite(slip) || slip == 0.0) {
            return out;
        }
        // Translation: unit vector along the motion, or along the command when nearly still.
        double ux = motion[0];
        double uy = motion[1];
        double length = Math.hypot(ux, uy);
        if (length < ANTI_SLIP_MIN_MOTION_SPEED) {
            ux = previous[0];
            uy = previous[1];
            length = Math.hypot(ux, uy);
            if (length == 0.0) {
                ux = next[0];
                uy = next[1];
                length = Math.hypot(ux, uy);
            }
        }
        if (length > 0.0) {
            ux /= length;
            uy /= length;
            double before = previous[0] * ux + previous[1] * uy;
            double after = next[0] * ux + next[1] * uy;
            double allowed = limitAlongMotion(before, after, slip);
            out[0] = next[0] + (allowed - after) * ux;
            out[1] = next[1] + (allowed - after) * uy;
        }
        // Turning: same rule along the measured turn direction.
        double turnSign = Math.abs(motion[2]) >= ANTI_SLIP_MIN_MOTION_TURN ? Math.signum(motion[2])
                : previous[2] != 0.0 ? Math.signum(previous[2]) : Math.signum(next[2]);
        if (turnSign != 0.0) {
            double allowed = limitAlongMotion(previous[2] * turnSign, next[2] * turnSign, slip);
            out[2] = allowed * turnSign;
        }
        return out;
    }

    /** The command's part along the motion: before = last loop, after = what the ramp wants. */
    static double limitAlongMotion(double before, double after, double slip) {
        if (slip > 0) {
            double cap = before > 0 ? before * ANTI_SLIP_SPIN_BACKOFF : before;
            return Math.min(after, cap);
        }
        double floor = before < 0 ? Math.min(0.0, before + ANTI_SLIP_SKID_RELEASE) : before;
        return Math.max(after, floor);
    }

    private static String formatRampTime(int milliseconds) {
        return milliseconds == 0 ? "Off" : milliseconds + " ms";
    }

    private void rampIntoManualHold(double elapsedSeconds, TelemetryMirror telemetryMirror) {
        turnPositionHold.reset();
        if (holdButton.pressed()) {
            holdRampRemainingSeconds = MANUAL_HOLD_RAMP_SECONDS;
            elapsedSeconds = 0.0;
        }

        boolean driving = appliedForward != 0.0 || appliedStrafe != 0.0 || appliedTurn != 0.0;
        if (driving && elapsedSeconds < holdRampRemainingSeconds) {
            double remaining = holdRampRemainingSeconds - elapsedSeconds;
            double fraction = remaining / holdRampRemainingSeconds;
            holdRampRemainingSeconds = remaining;

            // Start with the actual drive request, including any X/Y correction.
            // Keep the stick ramp in sync in case the driver releases the trigger early.
            forwardCommand = appliedForward * fraction;
            strafeCommand = appliedStrafe * fraction;
            double turn = appliedTurn * fraction;
            turnCommand = turn / TURN_MAX_SPEED;
            driveManually(forwardCommand, strafeCommand, turn, telemetryMirror);
            telemetryMirror.addData("Manual hold", "Ramping down");
            telemetryMirror.addData("X/Y Hold", "LT freeze: stopping");
        } else {
            hold();
            telemetryMirror.addData("Pedro", "HOLD (left trigger)");
            telemetryMirror.addData("X/Y Hold", "LT freeze: holding");
        }
    }

    private void driveWithTurnHold(boolean armed, boolean turnRequested, double elapsedSeconds,
                                   TelemetryMirror telemetryMirror) {
        Pose pose = null;
        Pose target = null;
        String status = "Off";
        double measuredSpeed = Double.NaN;
        if (armed) {
            Velocity velocity = follower.velocity();
            measuredSpeed = velocity == null ? Double.NaN : Math.hypot(velocity.vx, velocity.vy);
            double angularSpeed = velocity == null ? Double.NaN : Math.abs(velocity.omega);
            boolean validVelocity = Double.isFinite(measuredSpeed) && Double.isFinite(angularSpeed);
            pose = validVelocity ? follower.pose() : null;
            boolean settled = measuredSpeed <= TURN_HOLD_MAX_START_SPEED_INCHES_PER_SECOND
                    && angularSpeed <= TURN_HOLD_MAX_START_ANGULAR_SPEED
                    && Math.hypot(forwardCommand, strafeCommand) <= TURN_HOLD_TRANSLATION_THRESHOLD;
            target = turnPositionHold.update(pose, turnRequested, settled, elapsedSeconds);
            status = target != null ? "Active" : turnPositionHold.ready() ? "Ready" : "Center sticks and let bot settle";
            telemetryMirror.addData("Turn hold measured speed (in/s)", measuredSpeed);
        } else {
            turnPositionHold.reset();
        }
        if (turnPositionHoldAvailable) {
            telemetryMirror.addData("Turn position hold (hold gamepad 1 RT)", status);
        }

        if (target == null) {
            driveManually(forwardCommand, strafeCommand, TURN_MAX_SPEED * turnCommand, telemetryMirror);
            if (turnPositionHoldAvailable) {
                String displayStatus = armed && !turnPositionHold.ready() ? "Settling" : status;
                telemetryMirror.addData("X/Y Hold", Double.isFinite(measuredSpeed)
                        ? String.format(Locale.ROOT, "%s / %.2f in/s", displayStatus, measuredSpeed) : displayStatus);
            }
            return;
        }
        double errorX = target.x() - pose.x();
        double errorY = target.y() - pose.y();
        double distance = Math.hypot(errorX, errorY);
        double correction = Range.clip((distance - TURN_HOLD_TOLERANCE_INCHES) * TURN_HOLD_GAIN,
                0.0, TURN_HOLD_MAX_CORRECTION);
        double scale = distance > 0.0 ? correction / distance : 0.0;
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        // Rotate the field error into the robot's forward and strafe axes.
        double forward = scale * (cos * errorX + sin * errorY);
        double strafe = scale * (-sin * errorX + cos * errorY);
        driveManually(forward, strafe, TURN_MAX_SPEED * turnCommand, telemetryMirror);
        telemetryMirror.addData("X/Y Hold", String.format(Locale.ROOT, "Active / err %.2f in", distance));
        telemetryMirror.addData("Turn hold error (in)", distance);
        telemetryMirror.addData("Turn hold forward correction", forward);
        telemetryMirror.addData("Turn hold strafe correction", strafe);
    }

    void runTargeting(Gamepad trackingGamepad, TelemetryMirror telemetryMirror) {
        if (!initialized) {
            init(telemetryMirror, null);
        }
        follower.update();
        holdButton.update(false);
        resetDriveCommands();
        driveTimer.reset();
        double turnSpeed = -TURN_MAX_SPEED * trackingGamepad.right_stick_x;
        driveManually(0, 0, turnSpeed, telemetryMirror);
    }

    private void driveManually(double forward, double strafe, double turn, TelemetryMirror telemetryMirror) {
        follower.manual(forward, strafe, turn);
        appliedForward = forward;
        appliedStrafe = strafe;
        appliedTurn = turn;
        telemetryMirror.addData("Pedro", String.format(Locale.ROOT,
                "FWD %+.2f STR %+.2f TURN %+.2f", forward, strafe, turn));
    }

    private void updateRampTime(Gamepad gamepad) {
        rampSlower.update(gamepad.left_bumper);
        rampFaster.update(gamepad.right_bumper);
        if (rampSlower.pressed() != rampFaster.pressed()) {
            int adjustment = rampSlower.pressed() ? RAMP_STEP_MS : -RAMP_STEP_MS;
            if (gamepad.x) {
                rampDownTimeMs = Range.clip(rampDownTimeMs + adjustment, 0, MAX_RAMP_MS);
            } else {
                rampUpTimeMs = Range.clip(rampUpTimeMs + adjustment, 0, MAX_RAMP_MS);
            }
        }
    }

    private void resetDriveCommands() {
        turnPositionHold.reset();
        forwardCommand = 0.0;
        strafeCommand = 0.0;
        turnCommand = 0.0;
        appliedForward = 0.0;
        appliedStrafe = 0.0;
        appliedTurn = 0.0;
        holdRampRemainingSeconds = 0.0;
    }

    private double getDriveSpeed(Gamepad driveGamepad) {
        dpadUp.update(driveGamepad.dpad_up);
        dpadRight.update(driveGamepad.dpad_right);
        dpadDown.update(driveGamepad.dpad_down);
        dpadLeft.update(driveGamepad.dpad_left);

        if (dpadUp.pressed()) {
            driveSpeedModifier = 1.0;
        } else if (dpadRight.pressed()) {
            driveSpeedModifier = 0.75;
        } else if (dpadDown.pressed()) {
            driveSpeedModifier = 0.50;
        } else if (dpadLeft.pressed()) {
            driveSpeedModifier = 0.25;
        }

        return driveSpeedModifier;
    }

    @Override
    public void run(Gamepad driveGamepad, TelemetryMirror telemetryMirror) {
        run(driveGamepad, telemetryMirror, null);
    }

    @Override
    public void stop(TelemetryMirror telemetryMirror) {
        resetDriveCommands();
        try {
            follower.manual(0, 0, 0);
        } finally {
            stopMotors();
        }
        telemetryMirror.addData(SUBSYSTEM_NAME, STOPPED);
    }

    public void hold() {
        resetDriveCommands();
        // FIX: Modernized to use native .hold() and .pose() mapping
        follower.hold(follower.pose());
    }

    static final class TurnPositionHold {
        private double stationarySeconds;
        private Pose target;

        Pose update(Pose pose, boolean turnRequested, boolean settled, double elapsedSeconds) {
            if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                    || !Double.isFinite(pose.heading())) {
                reset();
                return null;
            }
            if (!turnRequested) {
                target = null;
                stationarySeconds = settled ? stationarySeconds + elapsedSeconds : 0.0;
            } else {
                if (target == null && settled && ready()) {
                    target = pose;
                }
                // Each turn consumes readiness. A turn that began while coasting stays manual.
                stationarySeconds = 0.0;
            }
            return target;
        }

        boolean ready() {
            return stationarySeconds >= TURN_HOLD_SETTLE_SECONDS;
        }

        void reset() {
            target = null;
            stationarySeconds = 0.0;
        }
    }
}
