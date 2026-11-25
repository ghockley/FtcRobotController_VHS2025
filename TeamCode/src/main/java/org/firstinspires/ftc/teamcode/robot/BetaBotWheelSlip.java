package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

/**
 * BetaBot wheel slip: compares each drive wheel's own encoder with how fast that wheel's
 * contact point is really moving, as measured by the unpowered odometry pods.
 *
 * Slip % = (wheel speed - ground speed) / ground speed. Positive = wheelspin, negative = skid,
 * driving forward or backward (dividing by the signed ground speed keeps that true in reverse).
 *
 * No gear ratio or wheel size is needed: each wheel learns its own inches-per-count (with sign)
 * while the robot drives gently and steadily, where wheels do not slip. Until a wheel has learned,
 * it shows "cal". Each run starts from the calibration measured on Nov 25, so it works right away.
 * While the robot is nearly still (under 5 in/s), the row shows "." or, if the wheel turns
 * anyway, "spin", because a percentage of almost-zero ground speed means nothing.
 */
public final class BetaBotWheelSlip {
    public static final String KEY = "Slip%";

    private static final String[] WHEELS = {"FL", "FR", "BL", "BR"};
    // Where each wheel encoder is plugged in (Nov 25): FL = Expansion Hub encoder 3,
    // FR = Control Hub encoder 3, BL = Control Hub encoder 0, BR = Control Hub encoder 1.
    private static final boolean[] ON_CONTROL_HUB = {false, true, true, true};
    private static final int[] ENCODER_PORT = {3, 3, 0, 1};
    private static final String[] WHEEL_MOTORS = {
            RobotConstants.Wheel.FRONT_LEFT, RobotConstants.Wheel.FRONT_RIGHT,
            RobotConstants.Wheel.BACK_LEFT, RobotConstants.Wheel.BACK_RIGHT};

    // Half track width + half wheelbase, in inches, for the turning term of mecanum kinematics.
    // From the BetaBot odometry layout drawing: 37 cm track, 26.5 cm wheelbase (assumed axle spacing).
    private static final double TURN_LEVER_IN = (37.0 / 2 + 26.5 / 2) / 2.54;

    // Calibration gates: learn only in gentle, steady driving where the wheels hold traction.
    private static final double LEARN_MAX_POWER = 0.5;
    private static final double LEARN_MIN_GROUND_SPEED = 3.0;   // in/s
    private static final double LEARN_MAX_TURN = 0.5;           // rad/s
    private static final double LEARN_MAX_ACCEL = 20.0;         // in/s^2
    private static final int LEARN_MIN_SAMPLES = 60;
    private static final double MIN_SPEED_FOR_PERCENT = 5.0;    // in/s
    private static final int LOG_INTERVAL_MS = 100;

    // Starting calibration, inches of ground travel per encoder count (sign = encoder direction),
    // fitted from the Nov 25 12:36 TeleOp drive (about 90 steady samples per wheel above 10 in/s).
    // Each run starts from these and keeps refining them while driving gently.
    private static final double[] START_INCHES_PER_COUNT = {0.02178, -0.02220, 0.02172, -0.02089};
    // The starting values count as this many samples at 1000 counts/s, so gentle driving can still move them.
    private static final double START_WEIGHT = LEARN_MIN_SAMPLES * 1000.0 * 1000.0;

    private final Follower follower;
    private final LynxModule controlHub;
    private final LynxModule expansionHub;
    private final DcMotor[] motors = new DcMotor[4];
    private final double[] sumGroundTimesCounts = new double[4];
    private final double[] sumCountsSquared = new double[4];
    private final int[] samples = new int[4];
    private final double[] slipPercent = new double[4];
    private final boolean[] slipValid = new boolean[4];
    // Latest values, for the screen and the capture log. Wheel speed is NaN until calibrated.
    private final double[] groundSpeed = new double[4];
    private final double[] wheelSpeed = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private double lastTurn;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private double lastForward;
    private double lastLeft;

    public BetaBotWheelSlip(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        LynxModule parent = null;
        LynxModule child = null;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.isParent()) {
                parent = hub;
            } else {
                child = hub;
            }
        }
        controlHub = parent;
        expansionHub = child;
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.tryGet(DcMotor.class, WHEEL_MOTORS[i]);
            sumCountsSquared[i] = START_WEIGHT;
            sumGroundTimesCounts[i] = START_INCHES_PER_COUNT[i] * START_WEIGHT;
            samples[i] = LEARN_MIN_SAMPLES;
        }
    }

    /** Call once per loop, after follower.update(). */
    public void update() {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        if (controlHub == null || expansionHub == null) {
            return;
        }
        LynxModule.BulkData controlEncoders = controlHub.getBulkData();
        LynxModule.BulkData expansionEncoders = expansionHub.getBulkData();

        // Pedro reports velocity in field coordinates; turn it into robot coordinates.
        Velocity velocity = follower.velocity();
        double heading = follower.pose().heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double forward = velocity.vx * cos + velocity.vy * sin;
        double left = -velocity.vx * sin + velocity.vy * cos;
        double turn = velocity.omega;
        double accel = Math.hypot(forward - lastForward, left - lastLeft) / dt;
        lastForward = forward;
        lastLeft = left;
        lastTurn = turn;

        // Ground speed of each wheel along its rolling direction (standard mecanum layout).
        double[] ground = {
                forward - left - TURN_LEVER_IN * turn,
                forward + left + TURN_LEVER_IN * turn,
                forward + left - TURN_LEVER_IN * turn,
                forward - left + TURN_LEVER_IN * turn};

        StringBuilder log = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            slipValid[i] = false;
            groundSpeed[i] = ground[i];
            wheelSpeed[i] = Double.NaN;
            int port = ENCODER_PORT[i];
            LynxModule.BulkData encoders = ON_CONTROL_HUB[i] ? controlEncoders : expansionEncoders;
            if (port < 0 || encoders.isFake()) {
                continue;
            }
            double counts = encoders.getMotorVelocity(port);
            double power = motors[i] == null ? 0 : Math.abs(motors[i].getPower());
            boolean gentle = power <= LEARN_MAX_POWER && Math.abs(ground[i]) >= LEARN_MIN_GROUND_SPEED
                    && Math.abs(turn) <= LEARN_MAX_TURN && accel <= LEARN_MAX_ACCEL && counts != 0;
            if (gentle) {
                sumGroundTimesCounts[i] += ground[i] * counts;
                sumCountsSquared[i] += counts * counts;
                samples[i]++;
            }
            if (samples[i] >= LEARN_MIN_SAMPLES && sumCountsSquared[i] > 0) {
                double inchesPerCount = sumGroundTimesCounts[i] / sumCountsSquared[i];
                wheelSpeed[i] = inchesPerCount * counts;
                // A percentage only means something while the robot is really moving.
                if (Math.abs(ground[i]) >= MIN_SPEED_FOR_PERCENT) {
                    slipPercent[i] = 100.0 * (wheelSpeed[i] - ground[i]) / ground[i];
                    slipValid[i] = true;
                }
                log.append(String.format(Locale.ROOT, " %s ground=%+.1f wheel=%+.1f", WHEELS[i], ground[i], wheelSpeed[i]));
            } else {
                log.append(String.format(Locale.ROOT, " %s ground=%+.1f counts=%+.0f cal=%d", WHEELS[i], ground[i], counts, samples[i]));
            }
        }
        if (logTimer.milliseconds() >= LOG_INTERVAL_MS) {
            RobotLog.ii("BetaBotSlip", "fwd=%+.1f left=%+.1f turn=%+.2f in/s,rad/s%s", forward, left, turn, log);
            logTimer.reset();
        }
    }

    /**
     * Index of the wheel slipping most right now (wheelspin or skid), or -1 if no wheel has a
     * reading. A wheel turning while the robot is nearly still counts as 100% wheelspin.
     */
    public int worstWheel() {
        // Ranked by inches per second, not %, because percentages blow up near standstill.
        int worst = -1;
        double worstSize = -1;
        for (int i = 0; i < 4; i++) {
            double slipSpeed = slipSpeed(i);
            if (Double.isFinite(slip(i)) && Double.isFinite(slipSpeed) && Math.abs(slipSpeed) > worstSize) {
                worst = i;
                worstSize = Math.abs(slipSpeed);
            }
        }
        return worst;
    }

    /** Wheel i speed minus its ground speed, in/s, signed like slip(): + wheelspin, - skid; NaN if unknown. */
    public double slipSpeed(int i) {
        if (!Double.isFinite(wheelSpeed[i])) {
            return Double.NaN;
        }
        double difference = wheelSpeed[i] - groundSpeed[i];
        double direction = Math.abs(groundSpeed[i]) >= MIN_SPEED_FOR_PERCENT ? groundSpeed[i] : wheelSpeed[i];
        return direction < 0 ? -difference : difference;
    }

    /** Slip of wheel i as a fraction (0.25 = 25% wheelspin, -0.25 = 25% skid); NaN if unknown. */
    public double slip(int i) {
        if (samples[i] < LEARN_MIN_SAMPLES || !Double.isFinite(wheelSpeed[i])) {
            return Double.NaN;
        }
        if (slipValid[i]) {
            return slipPercent[i] / 100.0;
        }
        return Math.abs(wheelSpeed[i]) >= MIN_SPEED_FOR_PERCENT ? 1.0 : 0.0;
    }

    public static String wheelName(int i) {
        return WHEELS[i];
    }

    /** Ground speed of wheel i along its rolling direction, in/s, from the pods. */
    public double groundSpeed(int i) {
        return groundSpeed[i];
    }

    /** Wheel i speed from its own encoder, in/s; NaN until calibrated or not wired. */
    public double wheelSpeed(int i) {
        return wheelSpeed[i];
    }

    /** Robot-frame motion from the pods: forward in/s, left in/s, turn rad/s. */
    public double forward() {
        return lastForward;
    }

    public double left() {
        return lastLeft;
    }

    public double turn() {
        return lastTurn;
    }

    public void addRow(TelemetryMirror telemetry) {
        StringBuilder row = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (i > 0) {
                row.append(' ');
            }
            row.append(WHEELS[i]);
            if (ENCODER_PORT[i] < 0) {
                row.append("   -");
            } else if (samples[i] < LEARN_MIN_SAMPLES) {
                row.append(" cal");
            } else if (!slipValid[i]) {
                // Robot nearly still: "spin" if the wheel is turning anyway, "." if both are still.
                boolean wheelTurning = Math.abs(wheelSpeed[i]) >= MIN_SPEED_FOR_PERCENT;
                row.append(wheelTurning ? "spin" : "   .");
            } else {
                row.append(String.format(Locale.ROOT, "%+4.0f", Math.max(-999, Math.min(999, slipPercent[i]))));
            }
        }
        telemetry.addData(KEY, row.toString());
    }
}
