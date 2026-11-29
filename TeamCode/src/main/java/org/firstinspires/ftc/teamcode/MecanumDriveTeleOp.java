package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.robot.BetaBotMotorPortTelemetry;
import org.firstinspires.ftc.teamcode.robot.BetaBotCapture;
import org.firstinspires.ftc.teamcode.robot.BetaBotWheelSlip;
import org.firstinspires.ftc.teamcode.robot.FlywheelOptionsScreen;
import org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive;
import org.firstinspires.ftc.teamcode.robot.Poses;
import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.HashSet;
import java.util.Locale;
import java.util.Set;

@TeleOp(name= MecanumDriveTeleOp.TELE_OP, group="Iterative Opmode")
public class MecanumDriveTeleOp extends PanelsOpMode {

    public static final String TELE_OP = "TeleOp";

    private static final boolean USE_PANELS = true;
    private static final int MECHANISM_READOUT_MS = 250;
    private static final String STICK_KEY = "Stick";
    // Bottom row: which code is running (git commit + build time), e.g. "0f3299d built 11-25 12:55".
    private static final String CODE_KEY = "Code";
    private static final String CODE_ID = codeId();
    // Which of Solomon's flywheel options are on (shown only when one is).
    private static final String FLYWHEEL_OPTIONS_KEY = "FlyOp";
    private static final Set<String> DRIVER_STATION_KEYS = Set.of(STICK_KEY, "Pedro", "Drive", "X/Y Hold", "Pose",
            PedroPathingMecanumDrive.ANTI_SLIP_KEY, CODE_KEY,
            "Intake running", "Flywheel", "Drive Mode", "FLYWHEEL FAULT", "WARNING", "Error (Drawing Failed!)");
    // Everyday Driver Station keys are at most 5 characters; MONOSPACE keeps the columns aligned.
    private static final int DRIVER_STATION_KEY_WIDTH = 5;

    private RobotBase robotBase;
    private FlywheelOptionsScreen flywheelOptions;
    private boolean showMechanismStatus;
    private BetaBotMotorPortTelemetry motorPortTelemetry;
    private BetaBotWheelSlip wheelSlip;
    private BetaBotCapture capture;
    private final ElapsedTime mechanismReadoutTimer = new ElapsedTime();
    private boolean mechanismsSampled;

    @Override
    public void init() {
        telemetryMirror = new TelemetryMirror(telemetry, USE_PANELS);

        telemetryMirror.addData("Code Version", BuildConfig.VERSION_NAME);
        telemetryMirror.addData("Code Build Time", BuildConfig.APP_BUILD_TIME);
        telemetryMirror.addData(TELE_OP, "initialized");
        telemetryMirror.update();

        robotBase = RobotBase.createForTeleOp(hardwareMap, enableTurnPositionHold());
        if (robotBase.getMecanumDrive() instanceof PedroPathingMecanumDrive) {
            ((PedroPathingMecanumDrive) robotBase.getMecanumDrive()).setRampSetup(rampSetup());
        }
        telemetryMirror.addData("Robot", String.valueOf(RobotBase.robotId(hardwareMap)));
        telemetryMirror.addData("Controls", rampSetup().label + " ramps: up " + rampSetup().upMs
                + " ms, down " + rampSetup().downMs + " ms");
        telemetryMirror.update();
        // Solomon's flywheel options: chosen on the INIT screen, remembered per robot, all off by default.
        flywheelOptions = new FlywheelOptionsScreen(hardwareMap.appContext, RobotBase.robotId(hardwareMap));
        robotBase.getShooter().setOptions(flywheelOptions.options());
        showMechanismStatus = RobotBase.robotId(hardwareMap) == RobotBase.RobotId.BETABOT;
        if (showMechanismStatus) {
            motorPortTelemetry = new BetaBotMotorPortTelemetry(hardwareMap);
        }
        follower = robotBase.getFollower();
        if (showMechanismStatus) {
            wheelSlip = new BetaBotWheelSlip(hardwareMap, follower);
            capture = new BetaBotCapture(hardwareMap);
        }
        follower.setPose(new Poses(Poses.Alliance.BLUE).get(Poses.NamedPose.LOWER_WALL_START));
        super.init();
    }

    /** Gamepad 1 RT X/Y hold while turning (BetaBot only; RobotBase checks the robot). */
    /** Short git commit from the version name (branch_count_sha) plus the build's date and time. */
    static String codeId() {
        String version = BuildConfig.VERSION_NAME;
        String commit = version.substring(version.lastIndexOf('_') + 1);
        String time = BuildConfig.APP_BUILD_TIME; // yyyy-MM-ddTHH:mm:ss.SSS+zone
        String built = time.length() >= 16 ? time.substring(5, 10) + " " + time.substring(11, 16) : time;
        return commit + " built " + built;
    }

    protected boolean enableTurnPositionHold() {
        return true;
    }

    /** Starting drive ramps for this TeleOp's control setup (Normal; see SolomonRampsTeleOp). */
    protected PedroPathingMecanumDrive.RampSetup rampSetup() {
        return PedroPathingMecanumDrive.RampSetup.NORMAL;
    }

    @Override
    public void init_loop() {
        flywheelOptions.update(gamepad1, telemetryMirror);
        telemetryMirror.update();
        super.init_loop();
    }

    @Override
    public void start() {
        telemetryMirror.setTelemetry(telemetry);
        Set<String> keys = new HashSet<>(DRIVER_STATION_KEYS);
        boolean flywheelOptionsOn = flywheelOptions.options().anyOn();
        if (flywheelOptionsOn) {
            keys.add("Fire");
            keys.add(FLYWHEEL_OPTIONS_KEY);
        }
        if (showMechanismStatus) {
            keys.remove("Intake running");
            // With a flywheel option on, keep its target / now / error line on the Driver Station.
            if (!flywheelOptionsOn) keys.remove("Flywheel");
            keys.addAll(motorPortTelemetry.driverStationKeys());
            keys.add(BetaBotWheelSlip.KEY);
            keys.add(BetaBotCapture.KEY);
            motorPortTelemetry.reset();
        }
        telemetryMirror.setDriverStationKeys(keys);
        if (showMechanismStatus) {
            telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
            telemetryMirror.setDriverStationKeyWidth(DRIVER_STATION_KEY_WIDTH);
        }
    }

    @Override
    public void loop() {
        telemetryMirror.addData(STICK_KEY, String.format(Locale.ROOT,
                "X %+.2f Y %+.2f L/R %+.2f LT %.2f RT %.2f",
                gamepad1.left_stick_x, 0.0 - gamepad1.left_stick_y,
                gamepad1.right_stick_x, gamepad1.left_trigger, gamepad1.right_trigger));
        // Apply the queued drive command in the same order as the working TeleOp build.
        follower.update();
        robotBase.run(gamepad1, gamepad2, telemetryMirror);
        if (showMechanismStatus) {
            addMechanismStatus();
            wheelSlip.update();
            wheelSlip.addRow(telemetryMirror);
            if (robotBase.getMecanumDrive() instanceof PedroPathingMecanumDrive) {
                int worst = wheelSlip.worstWheel();
                ((PedroPathingMecanumDrive) robotBase.getMecanumDrive()).setWheelSlip(
                        worst < 0 ? Double.NaN : wheelSlip.slip(worst),
                        worst < 0 ? Double.NaN : wheelSlip.slipSpeed(worst),
                        worst < 0 ? "" : BetaBotWheelSlip.wheelName(worst),
                        wheelSlip.forward(), wheelSlip.left(), wheelSlip.turn());
            }
            capture.update(gamepad1, follower, wheelSlip, telemetryMirror);
            motorPortTelemetry.addReadings(telemetryMirror);
        }
        Pose pose = follower.pose();
        double heading = Math.toDegrees(pose.heading());
        telemetryMirror.addData("Pose", String.format(Locale.ROOT, "X %.2f Y %.2f H %.1f deg",
                pose.x(), pose.y(), heading));
        telemetryMirror.addData("x", pose.x());
        telemetryMirror.addData("y", pose.y());
        telemetryMirror.addData("heading", heading);
        if (flywheelOptions.options().anyOn()) {
            telemetryMirror.addData(FLYWHEEL_OPTIONS_KEY, FlywheelOptionsScreen.summary(flywheelOptions.options()));
        }
        telemetryMirror.addData(CODE_KEY, CODE_ID);
        telemetryMirror.update();
        super.loop();
    }

    private void addMechanismStatus() {
        if (!mechanismsSampled || mechanismReadoutTimer.milliseconds() >= MECHANISM_READOUT_MS) {
            // The readouts also write the BetaBotMechanisms log lines while a mechanism is commanded.
            // Intake encoder ports now carry wheel encoders, so only the flywheel readout is logged.
            robotBase.getShooter().flywheelReadout();
            // The flywheel runs on a velocity target, so show on/off instead of its power reading.
            boolean flywheelOn = !robotBase.getShooter().flywheelCommandText().equals("off");
            motorPortTelemetry.setCommandText(BetaBotMotorPortTelemetry.FLYWHEEL_KEY, flywheelOn ? "   on" : "  off");
            mechanismsSampled = true;
            mechanismReadoutTimer.reset();
        }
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
