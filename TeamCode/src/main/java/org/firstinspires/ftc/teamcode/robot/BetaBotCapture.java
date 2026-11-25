package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

/**
 * BetaBot capture button: press gamepad 1 Back and every TeleOp loop for the next 3 seconds is
 * written to the Control Hub log as one "BetaBotCapture" line, all from the same instant:
 * sticks, pose, pod-measured motion, all 8 encoder inputs, wheel power, wheel current, and
 * ground vs wheel speed per wheel. Pull it with logcat (see BETABOT_CHEATSHEET.md).
 */
public final class BetaBotCapture {
    public static final String KEY = "Cap";
    private static final double DURATION_S = 3.0;
    private static final double SHOW_DONE_S = 3.0;
    private static final String[] WHEEL_MOTORS = {
            RobotConstants.Wheel.FRONT_LEFT, RobotConstants.Wheel.FRONT_RIGHT,
            RobotConstants.Wheel.BACK_LEFT, RobotConstants.Wheel.BACK_RIGHT};

    private final DButton button = new DButton();
    private final LynxModule controlHub;
    private final LynxModule expansionHub;
    private final DcMotorEx[] wheels = new DcMotorEx[4];
    private final ElapsedTime timer = new ElapsedTime();
    private boolean recording;
    private boolean everRecorded;
    private int captureNumber;
    private int lines;

    public BetaBotCapture(HardwareMap hardwareMap) {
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
            wheels[i] = hardwareMap.tryGet(DcMotorEx.class, WHEEL_MOTORS[i]);
        }
    }

    /** Call once per loop, after the drive and slip updates. */
    public void update(Gamepad driver, Follower follower, BetaBotWheelSlip slip, TelemetryMirror telemetry) {
        button.update(driver.back);
        if (button.pressed() && !recording) {
            recording = true;
            everRecorded = true;
            captureNumber++;
            lines = 0;
            timer.reset();
            RobotLog.ii("BetaBotCapture", "#%d START", captureNumber);
        }
        if (recording) {
            writeLine(driver, follower, slip);
            if (timer.seconds() >= DURATION_S) {
                recording = false;
                RobotLog.ii("BetaBotCapture", "#%d END lines=%d", captureNumber, lines);
                timer.reset();
            }
        }
        if (recording) {
            telemetry.addData(KEY, String.format(Locale.ROOT, "REC #%d %.1fs", captureNumber, timer.seconds()));
        } else if (everRecorded && timer.seconds() < SHOW_DONE_S) {
            telemetry.addData(KEY, String.format(Locale.ROOT, "saved #%d, %d lines", captureNumber, lines));
        }
    }

    private void writeLine(Gamepad driver, Follower follower, BetaBotWheelSlip slip) {
        StringBuilder b = new StringBuilder();
        Pose pose = follower.pose();
        b.append(String.format(Locale.ROOT, "#%d t=%.3f stick x=%+.2f y=%+.2f turn=%+.2f",
                captureNumber, timer.seconds(), driver.left_stick_x, -driver.left_stick_y, driver.right_stick_x));
        b.append(String.format(Locale.ROOT, " pose x=%.2f y=%.2f h=%.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        b.append(String.format(Locale.ROOT, " move fwd=%+.1f left=%+.1f turn=%+.2f",
                slip.forward(), slip.left(), slip.turn()));
        appendEncoders(b, "CH", controlHub);
        appendEncoders(b, "EH", expansionHub);
        for (int i = 0; i < 4; i++) {
            DcMotorEx wheel = wheels[i];
            double power = wheel == null ? Double.NaN : wheel.getPower();
            double amps = wheel == null ? Double.NaN : wheel.getCurrent(CurrentUnit.AMPS);
            b.append(String.format(Locale.ROOT, " %s pwr=%+.2f A=%.2f ground=%+.1f wheel=%+.1f",
                    BetaBotWheelSlip.wheelName(i), power, amps, slip.groundSpeed(i), slip.wheelSpeed(i)));
        }
        RobotLog.ii("BetaBotCapture", "%s", b);
        lines++;
    }

    private static void appendEncoders(StringBuilder b, String label, LynxModule hub) {
        if (hub == null) {
            return;
        }
        LynxModule.BulkData data = hub.getBulkData();
        if (data.isFake()) {
            return;
        }
        b.append(' ').append(label).append(" c/s=");
        for (int port = 0; port < 4; port++) {
            if (port > 0) {
                b.append(',');
            }
            b.append(data.getMotorVelocity(port));
        }
    }
}
