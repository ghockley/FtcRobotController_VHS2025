package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.DButton;

import java.util.Locale;

/**
 * Three-pod odometry calibration on the Driver Hub, without the Pedro AutoTune web page.
 * Gamepad 1. Drive motors stay unpowered (float); you push the robot by hand.
 *
 *   A ............ zero the pod counts (do this before each push)
 *   X ............ save FORWARD: push the robot straight forward exactly D inches first
 *   Y ............ save STRAFE: push the robot to its left exactly D inches first
 *   B ............ save TURN: rotate the robot N full turns counterclockwise in place first
 *   D-pad up/down  D +/- 6 inches (default 48)      D-pad left/right  N -/+ 1 turn (default 1)
 *
 * Counts are raw encoder ticks, the same thing Pedro's localizer reads before its direction
 * multiplier, so the directions and numbers shown can be copied into pedro/Constants.java.
 * Every saved step is also written to the robot log under the tag "PodCal".
 */
@TeleOp(name = "Pod Calibration (no web page)", group = "Diagnostics")
public class PodCalibrationOpMode extends OpMode {
    private static final String TAG = "PodCal";

    // Pod encoder ports, by the motor name whose encoder socket the pod plugs into.
    private static final String LEFT = RobotConstants.EncoderWheel.LEFT;
    private static final String RIGHT = RobotConstants.EncoderWheel.RIGHT;
    private static final String STRAFE = RobotConstants.EncoderWheel.CENTER;
    private static final String[] DRIVE = {RobotConstants.Wheel.FRONT_LEFT, RobotConstants.Wheel.FRONT_RIGHT,
            RobotConstants.Wheel.BACK_LEFT, RobotConstants.Wheel.BACK_RIGHT};

    private DcMotorEx left;
    private DcMotorEx right;
    private DcMotorEx strafe;
    private final long[] zero = new long[3];

    private final DButton zeroButton = new DButton();
    private final DButton forwardButton = new DButton();
    private final DButton strafeButton = new DButton();
    private final DButton turnButton = new DButton();
    private final DButton distanceUp = new DButton();
    private final DButton distanceDown = new DButton();
    private final DButton turnsUp = new DButton();
    private final DButton turnsDown = new DButton();

    private double distance = 48.0;
    private int turns = 1;
    private final Calibration cal = new Calibration();
    private String lastAction = "Press A, then push forward and press X.";

    @Override
    public void init() {
        HardwareMap map = hardwareMap;
        for (String name : DRIVE) {
            DcMotor motor = map.tryGet(DcMotor.class, name);
            if (motor != null) {
                motor.setPower(0);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
        }
        left = map.tryGet(DcMotorEx.class, LEFT);
        right = map.tryGet(DcMotorEx.class, RIGHT);
        strafe = map.tryGet(DcMotorEx.class, STRAFE);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        zeroCounts();
    }

    @Override
    public void init_loop() {
        showScreen();
    }

    @Override
    public void loop() {
        Gamepad g = gamepad1;
        zeroButton.update(g.a);
        forwardButton.update(g.x);
        strafeButton.update(g.y);
        turnButton.update(g.b);
        distanceUp.update(g.dpad_up);
        distanceDown.update(g.dpad_down);
        turnsUp.update(g.dpad_right);
        turnsDown.update(g.dpad_left);

        if (distanceUp.pressed()) distance += 6;
        if (distanceDown.pressed()) distance = Math.max(6, distance - 6);
        if (turnsUp.pressed()) turns = Math.min(5, turns + 1);
        if (turnsDown.pressed()) turns = Math.max(1, turns - 1);

        long[] d = counts();
        if (zeroButton.pressed()) {
            zeroCounts();
            lastAction = "Zeroed. Push, then press X / Y / B.";
        } else if (forwardButton.pressed()) {
            lastAction = cal.saveForward(d[0], d[1], d[2], distance);
            zeroCounts();
        } else if (strafeButton.pressed()) {
            lastAction = cal.saveStrafe(d[0], d[1], d[2], distance);
            zeroCounts();
        } else if (turnButton.pressed()) {
            lastAction = cal.saveTurn(d[0], d[1], d[2], turns);
            zeroCounts();
        }
        if (!lastAction.isEmpty() && (forwardButton.pressed() || strafeButton.pressed() || turnButton.pressed())) {
            RobotLog.ii(TAG, "%s | %s", lastAction, cal.summary().replace('\n', ' '));
        }
        showScreen();
    }

    private void showScreen() {
        long[] d = counts();
        telemetry.addData("Pods", String.format(Locale.ROOT, "L%+7d R%+7d S%+7d", d[0], d[1], d[2]));
        telemetry.addData("Push", String.format(Locale.ROOT, "D %.0f in  N %d turn%s", distance, turns, turns == 1 ? "" : "s"));
        telemetry.addData("Last", lastAction);
        for (String line : cal.summary().split("\n")) {
            if (!line.isEmpty()) {
                int colon = line.indexOf(':');
                telemetry.addData(line.substring(0, colon), line.substring(colon + 1).trim());
            }
        }
        if (left == null || right == null || strafe == null) {
            telemetry.addData("MISSING", "pod motor name not in config: "
                    + (left == null ? LEFT + " " : "") + (right == null ? RIGHT + " " : "") + (strafe == null ? STRAFE : ""));
        }
        telemetry.addData("Keys", "A zero  X fwd  Y left  B turn");
        telemetry.update();
    }

    private void zeroCounts() {
        zero[0] = raw(left);
        zero[1] = raw(right);
        zero[2] = raw(strafe);
    }

    private long[] counts() {
        return new long[]{raw(left) - zero[0], raw(right) - zero[1], raw(strafe) - zero[2]};
    }

    /** Raw encoder ticks: getCurrentPosition() undone of the motor's own direction, as Pedro's Encoder does. */
    private static long raw(DcMotorEx motor) {
        if (motor == null) {
            return 0;
        }
        int position = motor.getCurrentPosition();
        return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -position : position;
    }

    /** The math, kept free of hardware so it can be unit tested. */
    static final class Calibration {
        // Forward step
        double leftTicksPerInch = Double.NaN;
        double rightTicksPerInch = Double.NaN;
        double leftDirection = 1;
        double rightDirection = 1;
        double strafeCrossDuringForward = Double.NaN;
        // Strafe step
        double strafeTicksPerInch = Double.NaN;
        double strafeDirection = 1;
        double forwardCrossDuringStrafe = Double.NaN;
        // Turn step
        double leftPodY = Double.NaN;
        double rightPodY = Double.NaN;
        double strafePodX = Double.NaN;

        String saveForward(long l, long r, long s, double inches) {
            if (l == 0 || r == 0) {
                return "FORWARD not saved: a pod read 0 (L " + l + ", R " + r + "). Check that pod.";
            }
            leftDirection = Math.signum(l);
            rightDirection = Math.signum(r);
            leftTicksPerInch = Math.abs(l) / inches;
            rightTicksPerInch = Math.abs(r) / inches;
            strafeCrossDuringForward = s / ((Math.abs(l) + Math.abs(r)) / 2.0);
            return String.format(Locale.ROOT, "FORWARD saved: L %d R %d ticks over %.0f in", l, r, inches);
        }

        String saveStrafe(long l, long r, long s, double inches) {
            if (s == 0) {
                return "STRAFE not saved: strafe pod read 0. Check the pod and its cable.";
            }
            strafeDirection = Math.signum(s);
            strafeTicksPerInch = Math.abs(s) / inches;
            forwardCrossDuringStrafe = ((l + r) / 2.0) / Math.abs(s);
            return String.format(Locale.ROOT, "STRAFE saved: S %d ticks over %.0f in", s, inches);
        }

        String saveTurn(long l, long r, long s, int turnCount) {
            if (Double.isNaN(forwardTicksToInches()) || Double.isNaN(strafeTicksToInches())) {
                return "TURN not saved: do FORWARD (X) and STRAFE (Y) first.";
            }
            double theta = 2 * Math.PI * turnCount; // counterclockwise is positive
            // A counterclockwise turn moves a forward pod at y by -y*theta and the strafe pod at x by x*theta.
            leftPodY = -(l * leftDirection) * forwardTicksToInches() / theta;
            rightPodY = -(r * rightDirection) * forwardTicksToInches() / theta;
            strafePodX = (s * strafeDirection) * strafeTicksToInches() / theta;
            return String.format(Locale.ROOT, "TURN saved: L %d R %d S %d ticks over %d turn%s", l, r, s,
                    turnCount, turnCount == 1 ? "" : "s");
        }

        double forwardTicksToInches() {
            if (Double.isNaN(leftTicksPerInch) || Double.isNaN(rightTicksPerInch)) {
                return Double.NaN;
            }
            return 2.0 / (leftTicksPerInch + rightTicksPerInch);
        }

        double strafeTicksToInches() {
            return Double.isNaN(strafeTicksPerInch) ? Double.NaN : 1.0 / strafeTicksPerInch;
        }

        static String direction(double sign) {
            return sign < 0 ? "REVERSE" : "FORWARD";
        }

        /** Result lines "Key: value" for the screen and the log. */
        String summary() {
            StringBuilder b = new StringBuilder();
            if (!Double.isNaN(forwardTicksToInches())) {
                b.append(String.format(Locale.ROOT, "fwdTicksToIn: %.7f%n", forwardTicksToInches()));
                b.append(String.format(Locale.ROOT, "L/R tpi: %.1f / %.1f (%+.1f%%)%n", leftTicksPerInch, rightTicksPerInch,
                        100 * (leftTicksPerInch - rightTicksPerInch) / ((leftTicksPerInch + rightTicksPerInch) / 2)));
                b.append(String.format(Locale.ROOT, "L/R dir: %s / %s%n", direction(leftDirection), direction(rightDirection)));
            }
            if (!Double.isNaN(strafeTicksToInches())) {
                b.append(String.format(Locale.ROOT, "strTicksToIn: %.7f%n", strafeTicksToInches()));
                b.append(String.format(Locale.ROOT, "S dir: %s%n", direction(strafeDirection)));
            }
            if (!Double.isNaN(strafePodX)) {
                b.append(String.format(Locale.ROOT, "podY L/R in: %+.2f / %+.2f%n", leftPodY, rightPodY));
                b.append(String.format(Locale.ROOT, "strafePodX: %+.2f in%n", strafePodX));
                b.append(String.format(Locale.ROOT, "turnTicksToRad: %.7f%n", forwardTicksToInches()));
            }
            return b.toString();
        }
    }
}
