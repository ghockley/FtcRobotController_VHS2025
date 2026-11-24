package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.IMecanumDrive;
import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

@Autonomous(name = "BetaBot Drive Self-Test", group = "Diagnostics")
public class DriveSelfTest extends LinearOpMode {
    private static final double MOTOR_PULSE_LIMIT_MS = 350;
    private static final int MOTOR_MOTION_TICKS = 5;
    private static final double MOTOR_IDLE_TICKS_PER_SECOND = 10;
    private static final double FLYWHEEL_TARGET_TICKS_PER_SECOND = 350;
    private static final double FLYWHEEL_SPEED_TOLERANCE = 35;
    private static final double FLYWHEEL_HOLD_MS = 1000;
    private static final double FLYWHEEL_TIMEOUT_MS = 2200;
    private static final long SAMPLE_MS = 10;
    private static final long SETTLE_MS = 250;

    private final Map<String, TestResult> results = new LinkedHashMap<>();
    private TelemetryMirror display;

    @Override
    public void runOpMode() {
        display = new TelemetryMirror(telemetry, true);
        if (RobotBase.robotId(hardwareMap) != RobotBase.RobotId.BETABOT) {
            showResults("Select BetaBot's 2026-plan-a profile");
            waitForStart();
            return;
        }

        DcMotor[] wheels = driveWheels(hardwareMap);
        Follower follower = Constants.create(hardwareMap);
        stopDrive(follower, wheels);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        try {
            showResults("Allow room for 3-inch strafes and 30-degree turns. Clear the intake and flywheel. START runs the tests.");
            waitForStart();
            for (Motion motion : Motion.values()) {
                if (!opModeIsActive()) {
                    return;
                }
                runPulse(follower, wheels, motion);
            }
            runMotorPulse("Intake", RobotConstants.Motor.INTAKE_BASE, -0.15);
            runMotorPulse("Intake assistant", RobotConstants.Motor.INTAKE_ASSISTANT, 0.15);
            runFlywheelTest();
            while (opModeIsActive()) {
                showResults("Complete. Press STOP to exit.");
                sleep(200);
            }
        } finally {
            stopDrive(follower, wheels);
            telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        }
    }

    private void runPulse(Follower follower, DcMotor[] wheels, Motion motion) {
        showResults("Testing " + motion.label);
        follower.update();
        Pose start = follower.pose();
        DrivePulse drive = motion.pulse;
        double distance = 0;
        String wheelPowers = "no sample";
        motion.queue(follower, drive.power);
        ElapsedTime pulse = new ElapsedTime();
        boolean sampledPowers = false;
        while (opModeIsActive() && pulse.milliseconds() < drive.timeoutMs) {
            follower.update();
            distance = motion.distance(start, follower.pose());
            if (!sampledPowers) {
                wheelPowers = String.format(Locale.ROOT, "%+.2f %+.2f %+.2f %+.2f",
                        wheels[0].getPower(), wheels[1].getPower(), wheels[2].getPower(), wheels[3].getPower());
                sampledPowers = true;
            }
            if (!Double.isFinite(distance) || Math.abs(distance) >= drive.target) {
                break;
            }
            sleep(SAMPLE_MS);
        }
        stopDrive(follower, wheels);
        if (!opModeIsActive()) {
            return;
        }

        if (!Double.isFinite(distance)) {
            recordResult(motion.label, false, "Invalid odometry");
            showResults("Stopped: invalid odometry");
            throw new IllegalStateException("Drive self-test stopped: invalid odometry");
        }
        boolean passed = distance >= drive.target;
        String reason = passed ? "" : distance <= -drive.target ? "Wrong way. " : "Timeout. ";
        recordResult(motion.label, passed,
                String.format(Locale.ROOT, "%s%+.2f/%.0f %s, power %s",
                        reason, distance, drive.target, drive.units, wheelPowers));
        showResults("Settling");
        sleep(SETTLE_MS);
    }

    private void runMotorPulse(String label, String deviceName, double power) {
        DcMotorEx motor = getStationaryMotor(label, deviceName);
        if (motor == null) {
            return;
        }
        long ticks = Math.abs(measureMotorTicks(motor, power));
        if (opModeIsActive()) {
            boolean passed = ticks >= MOTOR_MOTION_TICKS;
            recordResult(label, passed, String.format(Locale.ROOT, "%d ticks at %+.2f%s",
                    ticks, power, passed ? "" : ". Rotation unverified"));
            showResults("Settling");
            sleep(SETTLE_MS);
        }
    }

    private DcMotorEx getStationaryMotor(String label, String deviceName) {
        if (!opModeIsActive()) {
            return null;
        }
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, deviceName);
        if (motor == null) {
            recordResult(label, false, "Motor unavailable");
            return null;
        }
        showResults("Testing " + label);
        double velocity = motor.getVelocity();
        if (!Double.isFinite(velocity) || Math.abs(velocity) > MOTOR_IDLE_TICKS_PER_SECOND) {
            recordResult(label, false, "Motor moving or speed unavailable");
            return null;
        }
        return motor;
    }

    private long measureMotorTicks(DcMotorEx motor, double power) {
        int start = motor.getCurrentPosition();
        long ticks = 0;
        ElapsedTime pulse = new ElapsedTime();
        try {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            if (!opModeIsActive()) {
                return 0;
            }
            pulse.reset();
            motor.setPower(power);
            while (opModeIsActive() && pulse.milliseconds() < MOTOR_PULSE_LIMIT_MS) {
                ticks = (long) (motor.getCurrentPosition() - start);
                if (Math.abs(ticks) >= MOTOR_MOTION_TICKS) {
                    break;
                }
                sleep(SAMPLE_MS);
            }
        } finally {
            motor.setPower(0);
        }
        return ticks;
    }

    private void runFlywheelTest() {
        String label = "Flywheel";
        DcMotorEx motor = getStationaryMotor(label, RobotConstants.Motor.FLYWHEEL);
        if (motor == null) {
            return;
        }
        long probeTicks = measureMotorTicks(motor, 0.12);
        if (!opModeIsActive()) {
            return;
        }
        if (probeTicks < MOTOR_MOTION_TICKS) {
            recordResult(label, false, "Positive encoder motion unverified: " + probeTicks + " ticks");
            return;
        }

        ElapsedTime timer = new ElapsedTime();
        double inRangeSince = Double.NaN;
        double longestHoldMs = 0;
        double speed = 0;
        String fault = "";
        try {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            Shooter.PID.applyVelocityCoefficients(motor);
            if (!opModeIsActive()) {
                return;
            }
            motor.setVelocity(FLYWHEEL_TARGET_TICKS_PER_SECOND);
            timer.reset();
            while (opModeIsActive() && timer.milliseconds() < FLYWHEEL_TIMEOUT_MS) {
                speed = motor.getVelocity();
                double now = timer.milliseconds();
                if (!Double.isFinite(speed) || speed < -50 || speed > 900
                        || (now >= 1000 && speed < FLYWHEEL_TARGET_TICKS_PER_SECOND * 0.25)) {
                    fault = "Unexpected speed. ";
                    break;
                }
                if (Math.abs(speed - FLYWHEEL_TARGET_TICKS_PER_SECOND) <= FLYWHEEL_SPEED_TOLERANCE) {
                    if (Double.isNaN(inRangeSince)) {
                        inRangeSince = now;
                    }
                    longestHoldMs = Math.max(longestHoldMs, now - inRangeSince);
                    if (longestHoldMs >= FLYWHEEL_HOLD_MS) {
                        break;
                    }
                } else {
                    inRangeSince = Double.NaN;
                }
                sleep(SAMPLE_MS);
            }
        } finally {
            try {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            } finally {
                motor.setPower(0);
            }
        }
        if (opModeIsActive()) {
            recordResult(label, longestHoldMs >= FLYWHEEL_HOLD_MS, String.format(Locale.ROOT,
                    "%s%.0f ticks/s, %.2f s in range", fault, speed, longestHoldMs / 1000));
        }
    }

    private void recordResult(String label, boolean passed, String detail) {
        TestResult result = new TestResult(passed, detail);
        results.put(label, result);
        RobotLog.ii("DriveSelfTest", "%s: %s %s", label, result.status(), detail);
    }

    private void showResults(String status) {
        display.addLine(status);
        if (!results.isEmpty()) {
            display.addLine("Travel + means expected direction. Power order FL FR BL BR.");
        }
        for (Map.Entry<String, TestResult> entry : results.entrySet()) {
            TestResult result = entry.getValue();
            String statusText = result.status();
            String color = result.passed ? "#008000" : "#C62828";
            display.addData(entry.getKey(), statusText + " " + result.detail,
                    "<font color=\"" + color + "\"><b>" + statusText + "</b></font> " + result.detail);
        }
        display.update();
    }

    static DcMotor[] driveWheels(HardwareMap hardwareMap) {
        return new DcMotor[] {
            hardwareMap.get(DcMotor.class, RobotConstants.Wheel.FRONT_LEFT),
            hardwareMap.get(DcMotor.class, RobotConstants.Wheel.FRONT_RIGHT),
            hardwareMap.get(DcMotor.class, RobotConstants.Wheel.BACK_LEFT),
            hardwareMap.get(DcMotor.class, RobotConstants.Wheel.BACK_RIGHT)
        };
    }

    static void stopDrive(Follower follower, DcMotor[] wheels) {
        try {
            follower.stop();
        } finally {
            IMecanumDrive.stopMotors(wheels);
        }
    }

    private static final class TestResult {
        private final boolean passed;
        private final String detail;

        TestResult(boolean passed, String detail) {
            this.passed = passed;
            this.detail = detail;
        }

        String status() {
            return passed ? "PASS" : "FAIL";
        }
    }

    private enum DrivePulse {
        STRAIGHT(0.20, 1, 250, "in"),
        STRAFE(0.32, 3, 700, "in"),
        TURN(0.30, 30, 1000, "deg");

        private final double power;
        private final double target;
        private final int timeoutMs;
        private final String units;

        DrivePulse(double power, double target, int timeoutMs, String units) {
            this.power = power;
            this.target = target;
            this.timeoutMs = timeoutMs;
            this.units = units;
        }
    }

    enum Motion {
        FORWARD("Forward", 1, 0, 0, DrivePulse.STRAIGHT),
        BACK("Back", -1, 0, 0, DrivePulse.STRAIGHT),
        LEFT("Left", 0, 1, 0, DrivePulse.STRAFE),
        RIGHT("Right", 0, -1, 0, DrivePulse.STRAFE),
        CLOCKWISE("Clockwise", 0, 0, -1, DrivePulse.TURN),
        COUNTERCLOCKWISE("Counterclockwise", 0, 0, 1, DrivePulse.TURN);

        final String label;
        private final int forward;
        private final int strafe;
        private final int turn;
        private final DrivePulse pulse;

        Motion(String label, int forward, int strafe, int turn, DrivePulse pulse) {
            this.label = label;
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
            this.pulse = pulse;
        }

        boolean isTurn() {
            return turn != 0;
        }

        void queue(Follower follower, double power) {
            follower.manual(power * forward, power * strafe, power * turn);
        }

        double distance(Pose start, Pose end) {
            if (turn != 0) {
                double angle = end.heading() - start.heading();
                return turn * Math.toDegrees(Math.atan2(Math.sin(angle), Math.cos(angle)));
            }
            double dx = end.x() - start.x();
            double dy = end.y() - start.y();
            double cos = Math.cos(start.heading());
            double sin = Math.sin(start.heading());
            return forward * (cos * dx + sin * dy) + strafe * (-sin * dx + cos * dy);
        }
    }
}
