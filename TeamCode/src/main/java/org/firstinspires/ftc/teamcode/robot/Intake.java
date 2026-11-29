package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

public class Intake {
    private final DcMotor motor;
    private final DcMotor intakeAssistant;
    private boolean intakeRunning = false;
    final double intakeFwdPower = -1.0;
    final double intakeRevPower = 0.2;
    final double triggerDZ = 0.25;
    /** Solomon's idle reverse: with it on, the intake motor (not the assistant) runs backwards at 20% when idle. */
    private boolean idleReverse;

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
        } else if (idleReverse) {
            intakeAssistant.setPower(0);
            motor.setPower(intakeRevPower);
            telemetryMirror.addData("Intake", "idle reverse");
        } else {
            stop(telemetryMirror);
        }
    }

    /** Set every loop by TeleOp from the control map (off unless the map has the idle-reverse toggle). */
    public void setIdleReverse(boolean on) {
        idleReverse = on;
    }

    public boolean isIdleReverse() {
        return idleReverse;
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

    /** Fixed-width command text for the BetaBot Cmd row, e.g. "-80%" or "  off". */
    public String mainCommandText() {
        return BetaBotMotorPortTelemetry.percentText(motor.getPower());
    }

    public String assistCommandText() {
        return BetaBotMotorPortTelemetry.percentText(intakeAssistant.getPower());
    }

    public String intakeReadout() {
        return motorReadout(motor, RobotConstants.Motor.INTAKE_BASE);
    }

    public String assistReadout() {
        return motorReadout(intakeAssistant, RobotConstants.Motor.INTAKE_ASSISTANT);
    }

    // Every BetaBot intake motor is the same goBILDA 5203: one conversion for all of them.
    private String motorReadout(DcMotor motor, String name) {
        double power = motor.getPower();
        String command = power == 0 ? "Off" : String.format(Locale.ROOT, "%s %+.0f%%",
                intakeRunning ? "In" : "Reverse", power * 100);
        double countsPerSecond = motor instanceof DcMotorEx ? ((DcMotorEx) motor).getVelocity() : Double.NaN;
        if (power != 0) {
            RobotLog.ii("BetaBotMechanisms", "%s command=%s encoder=%+.1f ticks/s position=%+d ticks",
                    name, command, countsPerSecond, motor.getCurrentPosition());
        }
        if (!Double.isFinite(countsPerSecond)) {
            return command + " | enc n/a";
        }
        return String.format(Locale.ROOT, "%s | %+.0f RPM", command,
                BetaBotMotorPortTelemetry.motorRpm(countsPerSecond));
    }
}
