package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BetaBotMotorPortTelemetry;
import org.firstinspires.ftc.teamcode.robot.Poses;
import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.HashSet;
import java.util.Locale;
import java.util.Set;

@TeleOp(name= MecanumDriveTeleOp.TELE_OP, group="Iterative Opmode")
public class MecanumDriveTeleOp extends PanelsOpMode {

    public static final String TELE_OP = "TeleOp";

    private static final boolean USE_PANELS = true;
    private static final int MECHANISM_READOUT_MS = 250;
    private static final Set<String> DRIVER_STATION_KEYS = Set.of("COMMAND", "Pedro", "Drive", "X/Y Hold", "Pose",
            "Intake running", "Flywheel", "Drive Mode", "FLYWHEEL FAULT", "WARNING", "Error (Drawing Failed!)");
    private static final String FLYWHEEL_STATUS = "Flywheel status";
    private static final String INTAKE_STATUS = "Intake status";
    private static final String INTAKE_ASSIST_STATUS = "Intake assist";

    private RobotBase robotBase;
    private boolean showMechanismStatus;
    private final DButton motorPortsButton = new DButton();
    private BetaBotMotorPortTelemetry motorPortTelemetry;
    private Set<String> normalDriverStationKeys;
    private boolean showMotorPorts;
    private final ElapsedTime mechanismReadoutTimer = new ElapsedTime();
    private String flywheelReadout;
    private String intakeReadout;
    private String intakeAssistReadout;

    @Override
    public void init() {
        telemetryMirror = new TelemetryMirror(telemetry, USE_PANELS);

        telemetryMirror.addData("Code Version", BuildConfig.VERSION_NAME);
        telemetryMirror.addData("Code Build Time", BuildConfig.APP_BUILD_TIME);
        telemetryMirror.addData(TELE_OP, "initialized");
        telemetryMirror.update();

        robotBase = RobotBase.createForTeleOp(hardwareMap, enableTurnPositionHold());
        showMechanismStatus = RobotBase.robotId(hardwareMap) == RobotBase.RobotId.BETABOT;
        if (showMechanismStatus) {
            motorPortTelemetry = new BetaBotMotorPortTelemetry(hardwareMap);
        }
        follower = robotBase.getFollower();
        follower.setPose(new Poses(Poses.Alliance.BLUE).get(Poses.NamedPose.LOWER_WALL_START));
        super.init();
    }

    protected boolean enableTurnPositionHold() {
        return false;
    }

    @Override
    public void start() {
        telemetryMirror.setTelemetry(telemetry);
        Set<String> keys = new HashSet<>(DRIVER_STATION_KEYS);
        if (showMechanismStatus) {
            keys.remove("Intake running");
            keys.remove("Flywheel");
            keys.addAll(Set.of(FLYWHEEL_STATUS, INTAKE_STATUS, INTAKE_ASSIST_STATUS));
            keys.add(BetaBotMotorPortTelemetry.SCREEN_HINT);
        }
        normalDriverStationKeys = keys;
        telemetryMirror.setDriverStationKeys(normalDriverStationKeys);
    }

    @Override
    public void loop() {
        if (showMechanismStatus) {
            motorPortsButton.update(gamepad2.back);
            if (motorPortsButton.pressed()) {
                showMotorPorts = !showMotorPorts;
                if (showMotorPorts) {
                    motorPortTelemetry.reset();
                }
                telemetryMirror.setDriverStationKeys(showMotorPorts
                        ? motorPortTelemetry.driverStationKeys() : normalDriverStationKeys);
            }
        }
        telemetryMirror.addData("COMMAND", String.format(Locale.ROOT,
                "X %+.2f Y %+.2f L/R %+.2f LT %.2f RT %.2f",
                gamepad1.left_stick_x, 0.0 - gamepad1.left_stick_y,
                gamepad1.right_stick_x, gamepad1.left_trigger, gamepad1.right_trigger));
        // Apply the queued drive command in the same order as the working TeleOp build.
        follower.update();
        robotBase.run(gamepad1, gamepad2, telemetryMirror);
        if (showMechanismStatus) {
            addMechanismStatus();
            if (showMotorPorts) {
                motorPortTelemetry.addReadings(telemetryMirror);
            } else {
                telemetryMirror.addData(BetaBotMotorPortTelemetry.SCREEN_HINT, "G2 Back");
            }
        }
        Pose pose = follower.pose();
        double heading = Math.toDegrees(pose.heading());
        telemetryMirror.addData("Pose", String.format(Locale.ROOT, "X %.2f Y %.2f H %.1f deg",
                pose.x(), pose.y(), heading));
        telemetryMirror.addData("x", pose.x());
        telemetryMirror.addData("y", pose.y());
        telemetryMirror.addData("heading", heading);
        telemetryMirror.update();
        super.loop();
    }

    private void addMechanismStatus() {
        if (flywheelReadout == null || mechanismReadoutTimer.milliseconds() >= MECHANISM_READOUT_MS) {
            flywheelReadout = robotBase.getShooter().flywheelReadout();
            intakeReadout = robotBase.getIntake().intakeReadout();
            intakeAssistReadout = robotBase.getIntake().assistReadout();
            mechanismReadoutTimer.reset();
        }
        telemetryMirror.addData(FLYWHEEL_STATUS, flywheelReadout);
        telemetryMirror.addData(INTAKE_STATUS, intakeReadout);
        telemetryMirror.addData(INTAKE_ASSIST_STATUS, intakeAssistReadout);
    }

    @Override
    public void stop() {
        if (robotBase != null) {
            robotBase.stop(telemetryMirror);
        }
        // Drop the singleton so the next OpMode run rebuilds hardware from a fresh
        // HardwareMap instead of reusing devices from this (now closing) one.
        RobotBase.reset();
    }
}
