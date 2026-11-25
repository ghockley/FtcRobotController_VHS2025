package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;

import java.util.Locale;

@TeleOp(name = "BetaBot Intake 1 Encoder Check", group = "Diagnostics")
public class BetaBotIntakeEncoderCheck extends LinearOpMode {
    private static final String TAG = "IntakeEncoderCheck";
    private static final double TEST_POWER = 0.25;
    private static final double PULSE_LIMIT_MS = 450;
    private static final int SAMPLE_MS = 20;

    @Override
    public void runOpMode() {
        if (RobotBase.robotId(hardwareMap) != RobotBase.RobotId.BETABOT) {
            telemetry.addLine("Select the BetaBot 2026-plan-a profile.");
            telemetry.update();
            waitForStart();
            return;
        }

        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Motor.INTAKE_ASSISTANT);
        if (intake == null) {
            telemetry.addLine("intakeAssistant is unavailable on Control Hub port 1.");
            telemetry.update();
            waitForStart();
            return;
        }

        intake.setPower(0);
        telemetry.addLine("Control Hub port 1, intakeAssistant only. Clear the intake before START.");
        telemetry.addLine("After START, hold gamepad 1 A for positive or B for negative.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        DcMotor.RunMode savedMode = intake.getMode();
        int baseline = intake.getCurrentPosition();
        String positive = "Pending";
        String negative = "Pending";
        try {
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            waitForRelease();
            while (opModeIsActive()) {
                telemetry.addData("Encoder since START", "%+d ticks", intake.getCurrentPosition() - baseline);
                telemetry.addData("A (+)", positive);
                telemetry.addData("B (-)", negative);
                telemetry.addLine("Hold one button for up to 450 ms. Release before repeating.");
                telemetry.update();

                if (gamepad1.a != gamepad1.b) {
                    if (gamepad1.a) {
                        positive = measure(intake, true);
                    } else {
                        negative = measure(intake, false);
                    }
                    waitForRelease();
                }
                sleep(SAMPLE_MS);
            }
        } finally {
            intake.setPower(0);
            if (savedMode != DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
                intake.setMode(savedMode);
            }
        }
    }

    private String measure(DcMotorEx intake, boolean positive) {
        double velocity = intake.getVelocity();
        if (!Double.isFinite(velocity) || Math.abs(velocity) > 10) {
            return "Wait for the intake to stop.";
        }

        double power = positive ? TEST_POWER : -TEST_POWER;
        int start = intake.getCurrentPosition();
        int ticks = 0;
        ElapsedTime timer = new ElapsedTime();
        try {
            if (opModeIsActive() && buttonHeld(positive)) {
                intake.setPower(power);
                timer.reset();
                while (opModeIsActive() && buttonHeld(positive) && timer.milliseconds() < PULSE_LIMIT_MS) {
                    sleep(SAMPLE_MS);
                    ticks = intake.getCurrentPosition() - start;
                }
            }
        } finally {
            intake.setPower(0);
        }

        String status = Math.abs(ticks) < 2 ? "too few ticks"
                : Math.signum(ticks) == Math.signum(power) ? "sign matches" : "opposite sign";
        String result = String.format(Locale.ROOT, "%+.2f power, %+d ticks (%s)", power, ticks, status);
        RobotLog.ii(TAG, "%s", result);
        return result;
    }

    private boolean buttonHeld(boolean positive) {
        return positive ? gamepad1.a && !gamepad1.b : gamepad1.b && !gamepad1.a;
    }

    private void waitForRelease() {
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) {
            sleep(SAMPLE_MS);
        }
    }
}
