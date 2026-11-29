package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.robot.BetaBotMotorPortTelemetry;
import org.firstinspires.ftc.teamcode.robot.BetaBotCapture;
import org.firstinspires.ftc.teamcode.robot.BetaBotWheelSlip;
import org.firstinspires.ftc.teamcode.controls.ControlAction;
import org.firstinspires.ftc.teamcode.controls.ControlEngine;
import org.firstinspires.ftc.teamcode.controls.ControlMap;
import org.firstinspires.ftc.teamcode.controls.Controls;
import org.firstinspires.ftc.teamcode.controls.ControlsServer;
import org.firstinspires.ftc.teamcode.robot.FlywheelOptions;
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
    // Intake idle reverse on/off (shown only when the control map has the toggle).
    private static final String IDLE_REVERSE_KEY = "IdleR";
    private static final Set<String> DRIVER_STATION_KEYS = Set.of(STICK_KEY, "Pedro", "Drive", "X/Y Hold", "Pose",
            PedroPathingMecanumDrive.ANTI_SLIP_KEY, CODE_KEY,
            "Intake running", "Flywheel", "Drive Mode", "FLYWHEEL FAULT", "WARNING", "Error (Drawing Failed!)");
    // Everyday Driver Station keys are at most 5 characters; MONOSPACE keeps the columns aligned.
    private static final int DRIVER_STATION_KEY_WIDTH = 5;

    private RobotBase robotBase;
    /** The active control map turned into the driver/operator pads; null = gamepad 1 and 2 as they are. */
    private ControlEngine controls;
    private FlywheelOptions flywheelOptions = new FlywheelOptions();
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
        controls = loadControls();
        ControlMap map = controls == null ? null : controls.map();
        if (map != null && robotBase.getMecanumDrive() instanceof PedroPathingMecanumDrive) {
            ((PedroPathingMecanumDrive) robotBase.getMecanumDrive()).setRampTimes(map.name,
                    map.settings.rampUpMs, map.settings.rampDownMs);
        }
        // Solomon's flywheel options come from the control map (Solo turns them on; Normal leaves them off).
        if (map != null) flywheelOptions = map.flywheelOptions();
        robotBase.getShooter().setOptions(flywheelOptions);
        telemetryMirror.addData("Robot", String.valueOf(RobotBase.robotId(hardwareMap)));
        telemetryMirror.update();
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

    /**
     * The control map this robot uses (picked on the Controls page, else the build's starting map). If the maps
     * can't be read, TeleOp still runs with gamepad 1 and 2 exactly as before (the Normal layout).
     */
    private ControlEngine loadControls() {
        try {
            Controls.start(hardwareMap.appContext);
            return new ControlEngine(Controls.library(hardwareMap.appContext).active());
        } catch (Throwable t) {
            telemetryMirror.addData("WARNING", "Control maps not loaded (" + t.getClass().getSimpleName()
                    + "): Normal two-controller layout");
            return null;
        }
    }

    /** Name of the map in use, for the Code row and the INIT screen. */
    private String controlsName() {
        return controls == null ? "Normal (fallback)" : controls.map().name;
    }

    @Override
    public void init_loop() {
        telemetryMirror.addData("Controls", controlsName() + (controls != null && !controls.map().usesPad(2)
                ? " (gamepad 1 only)" : " (gamepad 1 drives, gamepad 2 runs the mechanisms)"));
        if (controls != null) {
            ControlMap map = controls.map();
            telemetryMirror.addData("Ramps", "up " + map.settings.rampUpMs + " ms, down " + map.settings.rampDownMs + " ms");
            telemetryMirror.addData("Flywheel options", FlywheelOptionsScreen.summary(flywheelOptions));
            for (String conflict : map.conflicts()) telemetryMirror.addData("Shared button", conflict);
        }
        telemetryMirror.addData("Change controls", "http://192.168.43.1:" + ControlsServer.PORT
                + " (robot Wi-Fi), then INIT again");
        Controls.publishLive(gamepad1, gamepad2, TELE_OP + " INIT");
        telemetryMirror.update();
        super.init_loop();
    }

    @Override
    public void start() {
        telemetryMirror.setTelemetry(telemetry);
        Set<String> keys = new HashSet<>(DRIVER_STATION_KEYS);
        boolean flywheelOptionsOn = flywheelOptions.anyOn();
        if (hasIdleReverse()) keys.add(IDLE_REVERSE_KEY);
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
        Gamepad driver = gamepad1;
        Gamepad operator = gamepad2;
        if (controls != null) {
            controls.update(gamepad1, gamepad2);
            driver = controls.driver();
            operator = controls.operator();
            robotBase.getIntake().setIdleReverse(controls.idleReverse());
            if (hasIdleReverse()) {
                telemetryMirror.addData(IDLE_REVERSE_KEY, controls.idleReverse() ? "intake idle reverse ON" : "off");
            }
        }
        Controls.publishLive(gamepad1, gamepad2, TELE_OP);
        robotBase.run(driver, operator, telemetryMirror);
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
            capture.update(driver, follower, wheelSlip, telemetryMirror);
            motorPortTelemetry.addReadings(telemetryMirror);
        }
        Pose pose = follower.pose();
        double heading = Math.toDegrees(pose.heading());
        telemetryMirror.addData("Pose", String.format(Locale.ROOT, "X %.2f Y %.2f H %.1f deg",
                pose.x(), pose.y(), heading));
        telemetryMirror.addData("x", pose.x());
        telemetryMirror.addData("y", pose.y());
        telemetryMirror.addData("heading", heading);
        if (flywheelOptions.anyOn()) {
            telemetryMirror.addData(FLYWHEEL_OPTIONS_KEY, FlywheelOptionsScreen.summary(flywheelOptions));
        }
        telemetryMirror.addData(CODE_KEY, CODE_ID + " " + controlsName());
        telemetryMirror.update();
        super.loop();
    }

    private boolean hasIdleReverse() {
        return controls != null && !ControlMap.NONE.equals(controls.map().binding(ControlAction.IDLE_REVERSE_TOGGLE));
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
