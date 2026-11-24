package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Iterator;
import java.util.Locale;

@TeleOp(name = "Flywheel Diagnostic V2", group = "Utility")
public class FlywheelDiagnostic extends LinearOpMode {
    private static final double OPEN_LOOP_POWER = 0.20;
    private static final double CLOSED_LOOP_TARGET = 350;
    private static final double SIGN_FLOOR = 50;
    private static final double MAX_TEST_SPEED = 900;
    private static final int SAMPLE_PERIOD_MS = 40;
    private static final double TEST_SECONDS = 3;

    @Override
    public void runOpMode() {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.Motor.FLYWHEEL);
        stopFlywheel(flywheel);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        boolean feedbackVerified = false;
        String lastResult = "Ready";
        try {
            telemetry.addLine("After START, hold A for open loop. Hold Y for closed loop after A passes.");
            telemetry.update();
            waitForStart();
            waitForButtonsReleased();
            while (opModeIsActive()) {
                telemetry.addData("Last result", lastResult);
                telemetry.addData("Open-loop feedback passed", feedbackVerified);
                telemetry.addLine("Hold A: open loop (+20% power), then Y: closed loop (+350 ticks/s)");
                telemetry.update();

                if (gamepad1.a == gamepad1.y) {
                    sleep(SAMPLE_PERIOD_MS);
                    continue;
                }
                boolean closedLoop = gamepad1.y;
                if (closedLoop && !feedbackVerified) {
                    lastResult = "Hold A first to check encoder direction";
                } else if (Math.abs(flywheel.getVelocity()) > SIGN_FLOOR) {
                    lastResult = "Wait for the wheel to stop before repeating";
                } else {
                    boolean passed = measure(flywheel, closedLoop);
                    if (!closedLoop || !passed) {
                        feedbackVerified = passed;
                    }
                    lastResult = passed ? "Feedback check passed" : "Feedback check incomplete or failed";
                }

                // Require a fresh press for every run, including after the timeout or a fault.
                waitForButtonsReleased();
            }
        } finally {
            stopFlywheel(flywheel);
        }
    }

    private boolean measure(DcMotorEx flywheel, boolean closedLoop) {
        StringBuilder trace = new StringBuilder();
        trace.append("elapsed_ms,interval_ms,mode,target_ticks_per_s,power_command,")
                .append("encoder_ticks,measured_ticks_per_s,count_delta_ticks_per_s,battery_v,event\n");
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        double battery = sensors.hasNext() ? sensors.next().getVoltage() : Double.NaN;
        DcMotor.RunMode mode = closedLoop ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        int previousPosition = flywheel.getCurrentPosition();
        long start = System.nanoTime();
        long previousTime = start;
        int consecutiveGoodSamples = 0;
        boolean wrongSignObserved = false;
        boolean faulted = false;
        String event = "released_or_stopped";

        try {
            if (!opModeIsActive() || !testButtonHeld(closedLoop)) {
                return false;
            }
            flywheel.setMode(mode);
            if (closedLoop) {
                Shooter.PID.applyVelocityCoefficients(flywheel);
                flywheel.setVelocity(CLOSED_LOOP_TARGET);
            } else {
                flywheel.setPower(OPEN_LOOP_POWER);
            }

            sleep(SAMPLE_PERIOD_MS);
            while (opModeIsActive() && testButtonHeld(closedLoop)) {
                int position = flywheel.getCurrentPosition();
                double velocity = flywheel.getVelocity();
                long now = System.nanoTime();
                double elapsedSeconds = (now - start) / 1e9;
                double intervalSeconds = (now - previousTime) / 1e9;
                double countVelocity = ((long) position - previousPosition) / intervalSeconds;
                previousPosition = position;
                previousTime = now;

                String sampleEvent = "sample";
                if (!Double.isFinite(velocity) || !Double.isFinite(countVelocity)) {
                    sampleEvent = "invalid_feedback";
                    faulted = true;
                } else if (Math.abs(velocity) > MAX_TEST_SPEED || Math.abs(countVelocity) > MAX_TEST_SPEED) {
                    sampleEvent = "unexpected_speed";
                    faulted = true;
                } else if (velocity < -SIGN_FLOOR || countVelocity < -SIGN_FLOOR) {
                    sampleEvent = "wrong_sign";
                    wrongSignObserved = true;
                    // Fixed power does not use feedback. Collect the rest of its short trace.
                    // In velocity mode, the same mismatch requires an immediate stop.
                    faulted = closedLoop;
                } else if (closedLoop && elapsedSeconds >= 1.5 && Math.abs(velocity) < Math.abs(CLOSED_LOOP_TARGET) * 0.25) {
                    sampleEvent = "speed_below_threshold";
                    faulted = true;
                }

                boolean goodSample = closedLoop
                        ? Math.abs(velocity - CLOSED_LOOP_TARGET) <= Math.abs(CLOSED_LOOP_TARGET) * 0.10
                        : velocity > SIGN_FLOOR && countVelocity > SIGN_FLOOR;
                consecutiveGoodSamples = goodSample ? consecutiveGoodSamples + 1 : 0;
                trace.append(String.format(Locale.US, "%.3f,%.3f,%s,%s,%s,%d,%.2f,%.2f,%.2f,%s\n",
                        elapsedSeconds * 1000, intervalSeconds * 1000, mode,
                        closedLoop ? Double.toString(CLOSED_LOOP_TARGET) : "",
                        closedLoop ? "" : Double.toString(OPEN_LOOP_POWER),
                        position, velocity, countVelocity, battery, sampleEvent));
                if (faulted || elapsedSeconds >= TEST_SECONDS) {
                    event = faulted ? sampleEvent : "timeout";
                    break;
                }
                telemetry.addData("Mode", mode);
                telemetry.addData("Encoder ticks/s", velocity);
                telemetry.addData("Count delta ticks/s", countVelocity);
                telemetry.addData("Sample", sampleEvent);
                telemetry.update();
                sleep(SAMPLE_PERIOD_MS);
            }
        } finally {
            stopFlywheel(flywheel);
            if (wrongSignObserved && !faulted) {
                event = "wrong_sign";
            }
            trace.append(String.format(Locale.US, "%.3f,,%s,,0,,,,,stop_%s\n",
                    (System.nanoTime() - start) / 1e6, mode, event));
            saveTrace(trace);
        }
        return !faulted && !wrongSignObserved && consecutiveGoodSamples >= 5;
    }

    private boolean testButtonHeld(boolean closedLoop) {
        return closedLoop ? gamepad1.y && !gamepad1.a : gamepad1.a && !gamepad1.y;
    }

    private void waitForButtonsReleased() {
        while (opModeIsActive() && (gamepad1.a || gamepad1.y)) {
            sleep(SAMPLE_PERIOD_MS);
        }
    }

    private void stopFlywheel(DcMotorEx flywheel) {
        try {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } finally {
            flywheel.setPower(0);
        }
    }

    private void saveTrace(StringBuilder trace) {
        File file = AppUtil.getInstance().getSettingsFile("flywheel-v2-" + System.currentTimeMillis() + ".csv");
        try (FileOutputStream output = new FileOutputStream(file)) {
            output.write(trace.toString().getBytes(StandardCharsets.UTF_8));
            telemetry.addData("Trace saved", file.getAbsolutePath());
        } catch (IOException error) {
            telemetry.addData("Trace save failed", error.getMessage());
        }
        telemetry.update();
    }
}
