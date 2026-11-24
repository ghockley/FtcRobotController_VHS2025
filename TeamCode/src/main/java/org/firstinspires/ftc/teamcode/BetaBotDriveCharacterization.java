package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.DriveSelfTest.Motion;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.EnumMap;
import java.util.Iterator;
import java.util.Locale;

@Autonomous(name = "BetaBot Drive Characterization", group = "Diagnostics")
public class BetaBotDriveCharacterization extends LinearOpMode {
    private static final String TAG = "DriveCharacterization";
    private static final long SAMPLE_MS = 20;
    private static final double STEP_POWER = 0.025;
    private static final double STEP_MS = 100;
    private static final double DETECT_INCHES = 0.06;
    private static final double DETECT_DEGREES = 0.5;
    private static final int DETECT_SAMPLES = 3;
    private static final Motion[] BREAKAWAY_TRIALS = {
        Motion.BACK, Motion.FORWARD, Motion.LEFT, Motion.RIGHT, Motion.CLOCKWISE, Motion.COUNTERCLOCKWISE
    };
    private static final Motion[] STRAIGHT_TRIALS = {
        Motion.BACK, Motion.FORWARD, Motion.FORWARD, Motion.BACK, Motion.BACK,
        Motion.FORWARD, Motion.FORWARD, Motion.BACK, Motion.BACK
    };

    private final StringBuilder csv = new StringBuilder(
            "phase,trial,direction,previous_direction,relation,elapsed_ms,command_power,"
            + "fl,fr,bl,br,x_in,y_in,heading_deg,projected_travel,battery_v\n");
    private final DelaySummary forward = new DelaySummary();
    private final DelaySummary back = new DelaySummary();
    private final EnumMap<Motion, Double> onsetPowers = new EnumMap<>(Motion.class);
    private Follower follower;
    private DcMotor[] wheels;
    private TelemetryMirror display;
    private Pose origin;
    private int trial;
    private String lastResult = "Waiting";
    private String traceFile;

    @Override
    public void runOpMode() {
        display = new TelemetryMirror(telemetry, true);
        if (RobotBase.robotId(hardwareMap) != RobotBase.RobotId.BETABOT) {
            showStatus("Select BetaBot's 2026-plan-a profile");
            waitForStart();
            return;
        }
        wheels = DriveSelfTest.driveWheels(hardwareMap);
        follower = Constants.create(hardwareMap);
        DriveSelfTest.stopDrive(follower, wheels);
        showStatus(leftProbeOnly()
                ? "Clear the left runway. START strafes left at 35%. STOP cancels."
                : "Use open floor around BetaBot. START moves the robot. STOP cancels.");
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        String completion = "Complete";
        try {
            follower.update();
            origin = follower.pose();
            boolean complete = leftProbeOnly()
                    ? runTrials(new Motion[] {Motion.LEFT}, TrialType.FIXED_LEFT)
                    : runTrials(BREAKAWAY_TRIALS, TrialType.RAMP) && runTrials(STRAIGHT_TRIALS, TrialType.STRAIGHT);
            if (!complete) {
                completion = "Stopped before all trials finished";
            }
        } finally {
            DriveSelfTest.stopDrive(follower, wheels);
            traceFile = saveTrace();
            if (!leftProbeOnly()) {
                RobotLog.ii(TAG, "Breakaway: %s", breakawaySummary());
                RobotLog.ii(TAG, "Forward onset: %s; back onset: %s", forward, back);
            }
        }
        while (opModeIsActive()) {
            showStatus(completion + ". Press STOP to exit.");
            sleep(200);
        }
    }

    protected boolean leftProbeOnly() {
        return false;
    }

    private boolean runTrials(Motion[] motions, TrialType type) {
        Motion previous = null;
        for (Motion motion : motions) {
            if (!waitUntilStill()) {
                lastResult = "Robot did not settle between trials";
                return false;
            }
            String relation = previous == null ? "first" : previous == motion ? "repeat" : "different";
            if (type == TrialType.STRAIGHT && previous != null && previous != motion) {
                relation = "reverse";
            }
            TrialResult result = runTrial(motion, previous, relation, type);
            if (!opModeIsActive() || result.limitReached) {
                return false;
            }
            if (Double.isFinite(result.onsetMs)) {
                if (type == TrialType.RAMP) {
                    onsetPowers.put(motion, result.onsetPower);
                } else if (type == TrialType.STRAIGHT && previous != null) {
                    DelaySummary resultSummary = motion == Motion.FORWARD ? forward : back;
                    resultSummary.add(previous == motion, result.onsetMs);
                }
            }
            previous = motion;
        }
        return true;
    }

    private TrialResult runTrial(Motion motion, Motion previous, String relation, TrialType type) {
        trial++;
        showStatus(type.label + " " + trial + " " + motion.label);
        follower.update();
        Pose start = follower.pose();
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        double voltage = sensors.hasNext() ? sensors.next().getVoltage() : Double.NaN;
        double threshold = motion.isTurn() ? DETECT_DEGREES : DETECT_INCHES;
        double command = -1;
        double firstSampleMs = Double.NaN;
        double firstSamplePower = Double.NaN;
        int motionSamples = 0;
        double travel = 0;
        double lastSampleMs = 0;
        TrialResult result = new TrialResult();
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeIsActive() && timer.milliseconds() < type.durationMs) {
                double elapsed = timer.milliseconds();
                double power = type == TrialType.RAMP
                        ? Math.min(type.power, STEP_POWER * (1 + (int) (elapsed / STEP_MS))) : type.power;
                if (command != power) {
                    motion.queue(follower, power);
                    command = power;
                }
                follower.update();
                Pose pose = follower.pose();
                double sampleMs = timer.milliseconds();
                lastSampleMs = sampleMs;
                travel = motion.distance(start, pose);
                appendSample(type, motion, previous, relation, sampleMs, command, pose, travel, voltage);

                if (!Double.isFinite(travel) || outsideTestArea(pose)) {
                    result.limitReached = true;
                    break;
                }
                if (!Double.isFinite(result.onsetMs)) {
                    if (travel >= threshold) {
                        if (motionSamples++ == 0) {
                            firstSampleMs = sampleMs;
                            firstSamplePower = command;
                        }
                        if (motionSamples >= DETECT_SAMPLES) {
                            result.onsetMs = firstSampleMs;
                            result.onsetPower = firstSamplePower;
                        }
                    } else {
                        motionSamples = 0;
                    }
                }
                if (distance(start, pose) >= type.travelLimit || headingChange(start, pose) >= 5) {
                    break;
                }
                sleep(SAMPLE_MS);
            }
        } finally {
            DriveSelfTest.stopDrive(follower, wheels);
        }
        String onset = Double.isFinite(result.onsetMs)
                ? String.format(Locale.ROOT, "%.3f power, %.0f ms", result.onsetPower, result.onsetMs)
                : "no confirmed onset";
        lastResult = String.format(Locale.ROOT, "%s %s: %s, %.2f %s in %.0f ms%s", motion.label, relation,
                onset, travel, motion.isTurn() ? "deg" : "in", lastSampleMs,
                result.limitReached ? ", test travel limit" : "");
        RobotLog.ii(TAG, "%s %s", type.label, lastResult);
        return result;
    }

    private boolean waitUntilStill() {
        follower.update();
        Pose reference = follower.pose();
        ElapsedTime wait = new ElapsedTime();
        ElapsedTime still = new ElapsedTime();
        while (opModeIsActive() && wait.milliseconds() < 1000) {
            follower.update();
            Pose now = follower.pose();
            double displacement = distance(reference, now);
            double change = headingChange(reference, now);
            if (!Double.isFinite(displacement) || !Double.isFinite(change) || outsideTestArea(now)) {
                return false;
            }
            if (displacement >= 0.04 || change >= 0.25) {
                still.reset();
                reference = now;
            } else if (still.milliseconds() >= 250) {
                return true;
            }
            sleep(SAMPLE_MS);
        }
        return false;
    }

    private void appendSample(TrialType type, Motion motion, Motion previous, String relation,
                              double elapsed, double command, Pose pose, double travel, double voltage) {
        csv.append(type.name().toLowerCase(Locale.ROOT)).append(',').append(trial).append(',').append(motion.label)
                .append(',').append(previous == null ? "" : previous.label).append(',').append(relation)
                .append(',').append(elapsed).append(',').append(command);
        for (DcMotor wheel : wheels) {
            csv.append(',').append(wheel.getPower());
        }
        csv.append(',').append(pose.x()).append(',').append(pose.y()).append(',')
                .append(Math.toDegrees(pose.heading())).append(',').append(travel).append(',').append(voltage)
                .append('\n');
    }

    private String saveTrace() {
        File file = AppUtil.getInstance().getSettingsFile("drive-characterization-" + System.currentTimeMillis() + ".csv");
        try (FileOutputStream output = new FileOutputStream(file)) {
            output.write(csv.toString().getBytes(StandardCharsets.UTF_8));
            RobotLog.ii(TAG, "Trace %s", file.getAbsolutePath());
            return file.getName();
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "Could not save drive characterization trace");
            return "Could not save trace";
        }
    }

    private void showStatus(String status) {
        display.addLine(status);
        display.addData("Last trial", lastResult);
        if (!leftProbeOnly()) {
            display.addData("Forward onset", forward.toString());
            display.addData("Back onset", back.toString());
            display.addData("Breakaway", breakawaySummary());
        }
        if (traceFile != null) {
            display.addData("CSV", traceFile);
        }
        display.update();
    }

    private String breakawaySummary() {
        double longitudinal = meanOnsetPower(Motion.FORWARD, Motion.BACK);
        if (!Double.isFinite(longitudinal)) {
            return "No matched fore/aft measurement yet";
        }
        double strafe = meanOnsetPower(Motion.LEFT, Motion.RIGHT);
        double turn = meanOnsetPower(Motion.CLOCKWISE, Motion.COUNTERCLOCKWISE);
        return String.format(Locale.ROOT, "Fore/aft %.1f%%, strafe %s, turn %s", longitudinal * 100,
                formatRatio(strafe, longitudinal), formatRatio(turn, longitudinal));
    }

    private double meanOnsetPower(Motion a, Motion b) {
        return (onsetPowers.getOrDefault(a, Double.NaN) + onsetPowers.getOrDefault(b, Double.NaN)) / 2;
    }

    private static String formatRatio(double power, double reference) {
        return Double.isFinite(power) ? String.format(Locale.ROOT, "%.2fx", power / reference) : "unverified";
    }

    private boolean outsideTestArea(Pose pose) {
        double ahead = Motion.FORWARD.distance(origin, pose);
        double right = Motion.RIGHT.distance(origin, pose);
        double heading = headingChange(origin, pose);
        // The current test surface has less clearance ahead and to the right of the starting pose.
        return !Double.isFinite(ahead) || !Double.isFinite(right) || !Double.isFinite(heading)
                || ahead >= 1.75 || right >= 1.75 || ahead <= -4 || right <= -4 || heading >= 9;
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(b.x() - a.x(), b.y() - a.y());
    }

    private static double headingChange(Pose a, Pose b) {
        return Math.abs(Motion.COUNTERCLOCKWISE.distance(a, b));
    }

    private enum TrialType {
        RAMP("Power ramp", 0.35, 1700, 1.0),
        STRAIGHT("Straight pulse", 0.28, 350, 0.75),
        FIXED_LEFT("Fixed left pulse", 0.35, 700, 3.0);

        private final String label;
        private final double power;
        private final int durationMs;
        private final double travelLimit;

        TrialType(String label, double power, int durationMs, double travelLimit) {
            this.label = label;
            this.power = power;
            this.durationMs = durationMs;
            this.travelLimit = travelLimit;
        }
    }

    private static final class TrialResult {
        private double onsetMs = Double.NaN;
        private double onsetPower = Double.NaN;
        private boolean limitReached;
    }

    private static final class DelaySummary {
        private double repeatSum;
        private double reverseSum;
        private int repeatCount;
        private int reverseCount;

        void add(boolean repeat, double delay) {
            if (repeat) {
                repeatSum += delay;
                repeatCount++;
            } else {
                reverseSum += delay;
                reverseCount++;
            }
        }

        @Override
        public String toString() {
            if (repeatCount == 0 || reverseCount == 0) {
                return "Waiting for matched trials";
            }
            return String.format(Locale.ROOT, "Repeat %.0f ms, reverse %.0f ms (%d/%d trials)",
                    repeatSum / repeatCount, reverseSum / reverseCount, repeatCount, reverseCount);
        }
    }
}
