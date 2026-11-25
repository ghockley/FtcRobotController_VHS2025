package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

public class Intake {
    // The BetaBot 5203 assist encoder reads the motor shaft, before the gearbox.
    private static final double ASSIST_TICKS_PER_MOTOR_REV = 28.0;
    // Main intake reports a generic motor type. Use the assist scale as a provisional estimate.
    private static final double ESTIMATED_MAIN_TICKS_PER_MOTOR_REV = ASSIST_TICKS_PER_MOTOR_REV;
    private final DcMotor motor;
    private final DcMotor intakeAssistant;
    private boolean intakeRunning = false;
    final double intakeFwdPower = -0.8;
    final double intakeRevPower = 0.2;
    final double triggerDZ = 0.25;

    public Intake(DcMotor intakeBase, DcMotor intakeAssistant) {
        this.motor = intakeBase;
        this.intakeAssistant = intakeAssistant;
    }


    public void run(Gamepad gamepad, TelemetryMirror telemetryMirror) {
        telemetryMirror.addData("Intake", "started");

        intakeRunning = (gamepad.right_trigger > triggerDZ);
        telemetryMirror.addData("Intake running", intakeRunning);

        if (intakeRunning) {
            loadBallToShooter(telemetryMirror);
        } else if (gamepad.right_bumper) {
            momentaryReverse(telemetryMirror);
        } else {
            stop(telemetryMirror);
        }
    }

    public void stop(TelemetryMirror telemetryMirror) {
        motor.setPower(0);
        intakeAssistant.setPower(0);
        telemetryMirror.addData("Intake", "stopped");
    }

    public void loadBallToShooter(TelemetryMirror telemetryMirror) {
        intakeAssistant.setPower(-intakeFwdPower);
        motor.setPower(intakeFwdPower);
    }

    public void momentaryReverse(TelemetryMirror telemetryMirror) {
        intakeAssistant.setPower(-intakeRevPower);
        motor.setPower(intakeRevPower);
    }

    public String intakeReadout() {
        return motorReadout(motor, RobotConstants.Motor.INTAKE_BASE, ESTIMATED_MAIN_TICKS_PER_MOTOR_REV, true);
    }

    public String assistReadout() {
        return motorReadout(intakeAssistant, RobotConstants.Motor.INTAKE_ASSISTANT, ASSIST_TICKS_PER_MOTOR_REV, false);
    }

    private String motorReadout(DcMotor motor, String name, double motorShaftTicksPerRev, boolean estimatedScale) {
        double power = motor.getPower();
        String command = power == 0 ? "Off" : String.format(Locale.ROOT, "%s %+.0f%%",
                intakeRunning ? "In" : "Reverse", power * 100);
        double ticksPerSecond = motor instanceof DcMotorEx ? ((DcMotorEx) motor).getVelocity() : Double.NaN;
        if (power != 0) {
            RobotLog.ii("BetaBotMechanisms", "%s command=%s encoder=%+.1f ticks/s position=%+d ticks",
                    name, command, ticksPerSecond, motor.getCurrentPosition());
        }

        MotorConfigurationType type = motor.getMotorType();
        boolean unspecifiedType = type.getXmlTag().equals(MotorConfigurationType.getUnspecifiedMotorType().getXmlTag());
        double ticksPerRev = unspecifiedType ? motorShaftTicksPerRev : type.getTicksPerRev();
        if (!Double.isFinite(ticksPerSecond)) {
            return command + " | Enc n/a";
        }
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0) {
            return String.format(Locale.ROOT, "%s | Enc %+.0f ticks/s", command, ticksPerSecond);
        }
        String units = "RPM";
        if (unspecifiedType) {
            units = estimatedScale ? "est. motor RPM" : "motor RPM";
        }
        return String.format(Locale.ROOT, "%s | Enc %+.0f %s", command, ticksPerSecond * 60.0 / ticksPerRev, units);
    }
}
