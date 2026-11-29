package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

public class RobotBase {

    /** Which robot this build is running on, identified by active config name. */
    public enum RobotId {
        ALPHABOT, BETABOT, UNKNOWN
    }

    /** Configuration file each robot runs (unique per robot, so it identifies the bot). */
    private static final String CONFIG_ALPHABOT = "2026 new";
    private static final String CONFIG_BETABOT = "2026-plan-a";

    /** Each robot's Control Hub serial number (fixed in the hub; `adb shell getprop ro.serialno`). */
    private static final String HUB_ALPHABOT = "8a4264b868a81765";
    private static final String HUB_BETABOT = "5251872430c05b74";

    private static RobotId CACHED_ID;
    private static final java.util.Map<String, RobotId> ROBOT_BY_CONFIG =
            java.util.Map.of(CONFIG_ALPHABOT, RobotId.ALPHABOT, CONFIG_BETABOT, RobotId.BETABOT);
    private static final java.util.Map<String, RobotId> ROBOT_BY_HUB =
            java.util.Map.of(HUB_ALPHABOT, RobotId.ALPHABOT, HUB_BETABOT, RobotId.BETABOT);

    /**
     * Identifies the robot so one build runs on both robots: by its Control Hub first (works
     * whatever the configuration file is called), then by the active configuration file name.
     * Looked up once per process and logged; callers can use it to pick per-robot constants
     * (e.g. pedro localizer configs).
     */
    public static RobotId robotId(HardwareMap hardwareMap) {
        if (CACHED_ID == null) {
            String config = activeConfigName(hardwareMap);
            String hub = controlHubSerial();
            CACHED_ID = robotIdFor(hub, config);
            if (CACHED_ID == RobotId.UNKNOWN) {
                RobotLog.ww("RobotBase", "Control Hub '" + hub + "' and active config '" + config
                        + "' match no robot; id UNKNOWN");
            }
            RobotLog.ii("RobotBase", "Control Hub '" + hub + "', active config '" + config + "' -> " + CACHED_ID);
        }
        return CACHED_ID;
    }

    /** The robot for a Control Hub serial, else for a configuration file name (UNKNOWN if neither). */
    public static RobotId robotIdFor(String hubSerial, String config) {
        RobotId byHub = hubSerial == null ? null
                : ROBOT_BY_HUB.get(hubSerial.trim().toLowerCase(java.util.Locale.ROOT));
        return byHub != null ? byHub : robotIdForConfig(config);
    }

    /** This Control Hub's serial number, or null if it can't be read. */
    public static String controlHubSerial() {
        try {
            @SuppressWarnings("deprecation") String serial = android.os.Build.SERIAL;
            if (serial != null && !serial.isEmpty() && !"unknown".equalsIgnoreCase(serial)) {
                return serial;
            }
        } catch (Throwable ignored) {
            // fall through to the system property
        }
        try {
            Class<?> props = Class.forName("android.os.SystemProperties");
            Object serial = props.getMethod("get", String.class).invoke(null, "ro.serialno");
            return serial instanceof String && !((String) serial).isEmpty() ? (String) serial : null;
        } catch (Throwable e) {
            return null;
        }
    }

    /** Name of the currently active configuration file, as shown on the Driver Station. */
    /** The robot a configuration file name belongs to (UNKNOWN if none). */
    public static RobotId robotIdForConfig(String config) {
        return ROBOT_BY_CONFIG.getOrDefault(config, RobotId.UNKNOWN);
    }

    public static String activeConfigName(HardwareMap hardwareMap) {
        android.app.Activity activity = (android.app.Activity) hardwareMap.appContext;
        return new RobotConfigFileManager(activity).getActiveConfig().getName();
    }

    protected boolean TELEOP_MODE = true;
    private static RobotBase INSTANCE;
    protected PedroPathingMecanumDrive mecanumDrive;
    protected Intake intake;
    protected Shooter shooter;
    protected FlowerCollection flowerCollection;
    protected Limelight limelight;
    protected Follower follower;

    /**
     * Singleton accessor
     * @param hardwareMap
     * @return singleton instance of the robot base
     */
    public static RobotBase getInstance(HardwareMap hardwareMap) {
        if (INSTANCE == null) {
            INSTANCE = new RobotBase(hardwareMap);
        }
        return INSTANCE;
    }

    public static RobotBase createForTeleOp(HardwareMap hardwareMap, boolean requestTurnPositionHold) {
        boolean enableTurnPositionHold = requestTurnPositionHold && robotId(hardwareMap) == RobotId.BETABOT;
        return new RobotBase(hardwareMap, true, enableTurnPositionHold);
    }

    /**
     * Discards the singleton so the next OpMode run rebuilds all hardware from a fresh
     * HardwareMap. Hardware device objects belong to the OpMode run that created them;
     * reusing them across runs leaves the Follower/localizer/motors bound to a dead
     * HardwareMap and drives erratically until the robot is power cycled.
     */
    public static void reset() {
        INSTANCE = null;
    }

    protected RobotBase(HardwareMap hardwareMap, boolean teleop) {
        this(hardwareMap, teleop, false);
    }

    private RobotBase(HardwareMap hardwareMap, boolean teleop, boolean enableTurnPositionHold) {
        this.TELEOP_MODE = teleop;

        DcMotor frontLeft = hardwareMap.get(DcMotor.class, RobotConstants.Wheel.FRONT_LEFT);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, RobotConstants.Wheel.FRONT_RIGHT);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, RobotConstants.Wheel.BACK_LEFT);
        DcMotor backRight = hardwareMap.get(DcMotor.class, RobotConstants.Wheel.BACK_RIGHT);

        if (TELEOP_MODE) {
            Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
            this.follower = follower;
            mecanumDrive = new PedroPathingMecanumDrive(frontLeft, frontRight, backLeft, backRight,
                    follower, enableTurnPositionHold);
        }

        intake = new Intake(hardwareMap.get(DcMotor.class, RobotConstants.Motor.INTAKE_BASE),
                hardwareMap.get(DcMotor.class, RobotConstants.Motor.INTAKE_ASSISTANT));

        shooter = new Shooter(hardwareMap.get(DcMotorEx.class, RobotConstants.Motor.FLYWHEEL),
                hardwareMap.get(Servo.class, RobotConstants.Motor.LAUNCH_SERVO), robotId(hardwareMap));
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            shooter.setBattery(hardwareMap.voltageSensor.iterator().next());   // for the hold-control option
        }

        flowerCollection = new FlowerCollection(hardwareMap.get(Servo.class, RobotConstants.Motor.COLLECT_SERVO),
                hardwareMap.tryGet(Servo.class, RobotConstants.Motor.COLLECT_SERVO_2)); // optional: BetaBot has one

        this.limelight = new Limelight(hardwareMap);
    }

    protected RobotBase(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public Shooter getShooter() { return shooter; }
    public Intake getIntake() { return intake; }
    public FlowerCollection getFlowerCollection() { return flowerCollection; }
    public IMecanumDrive getMecanumDrive() { return mecanumDrive; }
    public Follower getFollower() { return follower; }

    public void run(Gamepad driverGamepad, Gamepad subsystemGamepad, TelemetryMirror telemetry) {
        // Process camera tracking algorithms and button edges cleanly
        if (TELEOP_MODE) {
            limelight.run(subsystemGamepad, telemetry);
        }

        // Delegate control loops smoothly without modifying active hardware gamepad variables
        if (TELEOP_MODE) {
            if (limelight.isTargetingActive()) {
                // Route the custom tracking gamepad to Pedro Pathing to safely execute rotation commands
                mecanumDrive.runTargeting(limelight.getTrackingGamepad(), telemetry);
                telemetry.addData("Drive Mode", "Auto-Targeting Overrides Engaged");
            } else {
                // Hand total standard layout stick control back to the driver normally
                mecanumDrive.run(driverGamepad, telemetry);
            }
        }

        intake.run(subsystemGamepad, telemetry);
        shooter.run(subsystemGamepad, telemetry);
        flowerCollection.run(subsystemGamepad, telemetry);
    }

    public void stop(TelemetryMirror telemetry) {
        // One try/catch per subsystem: a failure in one stop (e.g. mecanumDrive)
        // must not skip the rest, or callers' RobotBase.reset() chain breaks and a
        // stale singleton with dead hardware objects survives into the next OpMode.
        //
        // Drive failsafe in teleop is mecanumDrive.stop(), which zeroes the wheels.
        // In autonomous the drive is Follower-owned; OpMode stop() overrides zero it
        // directly via PanelsOpMode.stopDriveMotors().
        if (TELEOP_MODE) {
            try { mecanumDrive.stop(telemetry); }
            catch (Exception e) { RobotLog.ww("RobotBase", "mecanumDrive stop failed: " + e); }
            try { limelight.stop(telemetry); }
            catch (Exception e) { RobotLog.ww("RobotBase", "limelight stop failed: " + e); }
            try { limelight.shutdownCamera(); }
            catch (Exception e) { RobotLog.ww("RobotBase", "limelight camera shutdown failed: " + e); }
        }
        try { intake.stop(telemetry); }
        catch (Exception e) { RobotLog.ww("RobotBase", "intake stop failed: " + e); }
        try { shooter.stop(telemetry); }
        catch (Exception e) { RobotLog.ww("RobotBase", "shooter stop failed: " + e); }
        try { flowerCollection.stop(telemetry); }
        catch (Exception e) { RobotLog.ww("RobotBase", "flowerCollection stop failed: " + e); }
    }
}

