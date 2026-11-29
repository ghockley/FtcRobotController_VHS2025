package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Locale;

public class Shooter {
    public static final String STOPPED = "stopped";
    public static final String FIRING = "firing";
    public static final String SUBSYSTEM_NAME = "Shooter";
    public static final String FLYWHEEL = "Flywheel";
    public static final String STARTED = "started";
    public static final String INITIALIZED = "initialized";
    private final DcMotorEx flywheel;
    private final Servo fireServo;
    private final int flywheelVelocitySign;

    private boolean initialized = false;

    final double flywheelSpeedRpm = 4414; // RPM

    double flywheelPower = 0.77;

    private static final double minFlywheelPower = 0.1;
    private static final double maxFlywheelPower = 1.0;
    final double FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION = (double) 28 /60;
    private double targetVelocity = flywheelPower * flywheelSpeedRpm
            * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION;

    private int lastFlywheelPosition = 0;
    private boolean use_encoder = true;

    public static class FiringServo {
        static double fireDownPos = 0.45;
    }

    final double fireUpPos = 0.15;

    final double firePeriodMs = 100; // ms
    private final ElapsedTime fireTimer = new ElapsedTime();
    double fireTime = 0;
    private static final double LOOP_LAG_WARN_MS = 100; // loop slower than this can swallow brief fire presses
    private final ElapsedTime loopTimer = new ElapsedTime();
    private static ElapsedTime stopWatch = new ElapsedTime();

    final double triggerDZ = 0.25;
    //control vars
    boolean flywheelRunning = false;

    DButton fireButton = new DButton();

    DButton dpadUp = new DButton();
    DButton dpadDown = new DButton();
    private PIDFCoefficients defaultPidCoefficients;

    private static final double MIN_TARGET_TPS = 100;   // don't sign-check tiny targets
    private static final double WRONG_DIR_TPS  = 50;    // ignore noise below this speed
    private static final double WRONG_DIR_MS   = 300;   // sign mismatch allowed before kill
    private static final double STALL_FRACTION = 0.25;  // "responding" = ≥25% of target
    private static final double STALL_MS       = 4000;  // grace for normal spool-up (~2s)
    private boolean flywheelFaulted = false;
    private final ElapsedTime faultTimer = new ElapsedTime();

    // Optional behaviors from Solomon's TeleOp (all off = the code above and below runs as before).
    private FlywheelOptions options = new FlywheelOptions();
    private final double flywheelPerMotor;   // AlphaBot 10:16 sprockets, BetaBot direct
    private VoltageSensor battery;           // for HOLD_CONTROL's battery compensation (optional)
    private double targetFlywheelRpm = FlywheelOptions.START_TARGET_RPM;   // REAL_RPM's target
    private double holdPower;
    private boolean fireLatched;

    public Shooter(DcMotorEx flywheel, Servo fireServo) {
        this(flywheel, fireServo, RobotBase.RobotId.UNKNOWN);
    }

    Shooter(DcMotorEx flywheel, Servo fireServo, RobotBase.RobotId robotId) {
        this.flywheel = flywheel;
        this.fireServo = fireServo;
        this.flywheelPerMotor = FlywheelOptions.flywheelPerMotor(robotId);
        // BetaBot's corrected encoder harness reports positive counts in its firing direction.
        flywheelVelocitySign = robotId == RobotBase.RobotId.BETABOT ? 1 : -1;
        // Keep the config-default direction (FORWARD): verified on the robot
        // 2026-11-14 via the servo-bench test — 0.15 = open/fire, 0.45 = closed/rest.
        // A REVERSE override here mirrors both ends and the servo will not hold fire.
    }

    private void killFlywheel(TelemetryMirror tm, String reason) {
        // CRITICAL: leave velocity mode FIRST. setVelocity(0) would NOT stop a
        // rail-locked loop — target 0 vs measured -2060 still commands 100% power.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setPower(0);  // ZeroPowerBehavior.BRAKE gives active braking
        flywheelFaulted = true;
        tm.addData("FLYWHEEL FAULT", reason);
    }

    private void flywheelFailsafe(TelemetryMirror tm) {

        double target = this.targetVelocity;
        double actual = flywheel.getVelocity();

        boolean wrongDir = Math.abs(target) > MIN_TARGET_TPS
                && Math.abs(actual) > WRONG_DIR_TPS
                && Math.signum(actual) != Math.signum(target);        // catches both rail traps

        boolean stalled = Math.abs(target) > MIN_TARGET_TPS
                && Math.abs(actual) < STALL_FRACTION * Math.abs(target); // dead motor/encoder

        if (wrongDir || stalled) {
            if (faultTimer.milliseconds() > (wrongDir ? WRONG_DIR_MS : STALL_MS)) {
                use_encoder = false; // failsafe to stop using encoder
            }
        } else {
            faultTimer.reset();  // healthy this loop
        }
    }


    private void init(TelemetryMirror telemetryMirror) {
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(use_encoder ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        reset(telemetryMirror); // Ensure firing servo at the starting position
        initialized = true;
        telemetryMirror.addData(SUBSYSTEM_NAME, INITIALIZED + ": " +
                (TELEOP_MODE ? "TeleOp Mode" : "Auto Mode"));
        defaultPidCoefficients = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    public static class PID {
        static double P = 22;
        static double I = 3;
        static double D = 0;
        static double F = 0;

        public static void applyVelocityCoefficients(DcMotorEx motor) {
            motor.setVelocityPIDFCoefficients(P, I, D, F);
        }
    }

    private void logMotorAttributes(DcMotorEx flywheel, TelemetryMirror telemetryMirror)
    {
        MotorConfigurationType type = flywheel.getMotorType();
        telemetryMirror.addData("motor type", type.getName());
        telemetryMirror.addData("xmlTag", type.getXmlTag());
        telemetryMirror.addData("ticksPerRev", type.getTicksPerRev());
        telemetryMirror.addData("gearing", type.getGearing());
        telemetryMirror.addData("maxRPM", type.getMaxRPM());
        telemetryMirror.addData("orientation", type.getOrientation());
        telemetryMirror.addData("measured direction", flywheel.getDirection());
        if (use_encoder) {
            telemetryMirror.addData("active PIDF", flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        }
    }

    private void getVelocityUsingEncoder(DcMotorEx flywheel, TelemetryMirror telemetryMirror)
    {
        // this calculates the velocity using the encoder. This *should* be consistent with what getVelocity()
        // observes
        double loopSeconds = stopWatch.seconds();
        stopWatch.reset();
        double velocity = (flywheel.getCurrentPosition() - lastFlywheelPosition) / loopSeconds;
        lastFlywheelPosition = flywheel.getCurrentPosition();

        telemetryMirror.addData("Calculated Velocity", velocity);
    }

    public void run(Gamepad gamepad, TelemetryMirror telemetryMirror) {
        if (!initialized) {
            init(telemetryMirror);
        }
        if (use_encoder) {
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(PID.P, PID.I, PID.D, PID.F));
        } else if (flywheel.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetryMirror.addData(SUBSYSTEM_NAME, STARTED);
        //double lastMillis = getRuntime();

        if (TELEOP_MODE) {
            dpadUp.update(gamepad.dpad_up);
            dpadDown.update(gamepad.dpad_down);
            if (options.isOn(FlywheelOptions.Option.REAL_RPM)) {
                // REAL_RPM: D-pad changes the real flywheel speed by 100 RPM, within this robot's limits.
                double step = dpadUp.pressed() ? FlywheelOptions.RPM_STEP
                        : dpadDown.pressed() ? -FlywheelOptions.RPM_STEP : 0;
                targetFlywheelRpm = FlywheelOptions.clampTarget(targetFlywheelRpm + step, flywheelPerMotor);
            } else
            // dpad up and down can change flywheel power by 5% of max power
            if (dpadUp.pressed()) {
                flywheelPower = Range.clip(flywheelPower + 0.01, minFlywheelPower, maxFlywheelPower);
            } else if (dpadDown.pressed()) {
                flywheelPower = Range.clip(flywheelPower - 0.01, minFlywheelPower, maxFlywheelPower);
            }

            flywheelRunning = (gamepad.left_trigger > triggerDZ);
            if (flywheelRunning) {
                if (options.isOn(FlywheelOptions.Option.REAL_RPM) || options.isOn(FlywheelOptions.Option.HOLD_CONTROL)) {
                    runFlywheelWithOptions(telemetryMirror);
                } else {
                    startFlywheel(telemetryMirror, flywheelPower);
                }
                flywheelFailsafe(telemetryMirror);
            } else {
                stop(telemetryMirror);
                faultTimer.reset();
            }

            telemetryMirror.addData("Current Speed: ", flywheel.getPower());
        }

        // Don't bind keys unless in teleop.
        if (TELEOP_MODE) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopMs > LOOP_LAG_WARN_MS) {
                telemetryMirror.addData("WARNING", String.format(
                        "Shooter loop took %.0f ms (>%.0f ms): a quick tap of the fire button can be missed", loopMs, LOOP_LAG_WARN_MS));
            }
            fireButton.update(gamepad.x);
            telemetryMirror.addData("Fire Button", fireButton.isHeld() ? "held" : "-");
            telemetryMirror.addData("Fire Servo Pos", fireServo.getPosition());
            boolean fireHeld = fireButton.isHeld();
            if (options.isOn(FlywheelOptions.Option.FIRE_WAITS)) {
                fireHeld = fireWaitsForSpeed(fireHeld, telemetryMirror);
            }
            // Hold the fire position the whole time the button is held (re-commanding
            // it every loop), then keep holding until firePeriodMs has elapsed since
            // the LAST fire command, using a dedicated timer. Measuring the hold with
            // time-between-loops breaks when the opmode loop runs slower than the hold
            // period: the next loop exhausts the budget and immediately resets.
            if (fireHeld) {
                fire(telemetryMirror);
                fireTimer.reset();
            } else if (fireTimer.milliseconds() >= firePeriodMs) {
                reset(telemetryMirror);
            }
        }
       // fireTime -= getRuntime() - lastMillis;
    }

    public void stop(TelemetryMirror telemetry) {
        stopFlywheel(telemetry);
    }

    /** Which of Solomon's flywheel behaviors are on (set before START). */
    public void setOptions(FlywheelOptions options) {
        this.options = options == null ? new FlywheelOptions() : options;
    }

    /** Battery sensor for HOLD_CONTROL's voltage compensation (without it, power is not scaled). */
    public void setBattery(VoltageSensor battery) {
        this.battery = battery;
    }

    /** Real flywheel RPM in the firing direction, from the motor encoder and this robot's sprockets. */
    double measuredFlywheelRpm() {
        return flywheel.getVelocity() * flywheelVelocitySign / FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION
                * flywheelPerMotor;
    }

    /** The real flywheel RPM being asked for, in either mode. */
    double targetFlywheelRpm() {
        return options.isOn(FlywheelOptions.Option.REAL_RPM) ? targetFlywheelRpm
                : flywheelPower * flywheelSpeedRpm * flywheelPerMotor;
    }

    /**
     * REAL_RPM and/or HOLD_CONTROL. The target is real flywheel RPM (REAL_RPM) or, as before, a percent
     * of 4414 motor RPM. HOLD_CONTROL drives raw power (Solomon's full-power / hold); otherwise the SDK's
     * velocity control runs as before. targetVelocity is kept up to date so the failsafe still works, and
     * after an encoder fault the flywheel falls back to plain power like the original Shooter.
     */
    private void runFlywheelWithOptions(TelemetryMirror telemetryMirror) {
        double targetRpm = targetFlywheelRpm();
        double motorRpm = targetRpm / flywheelPerMotor;
        targetVelocity = motorRpm * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION * flywheelVelocitySign;
        double measuredRpm = measuredFlywheelRpm();
        String how;
        if (!use_encoder) {
            double power = Range.clip(motorRpm / flywheelSpeedRpm, minFlywheelPower, maxFlywheelPower);
            flywheel.setPower(power);
            how = String.format(Locale.ROOT, "encoder fault: plain power %.0f%%", power * 100);
        } else if (options.isOn(FlywheelOptions.Option.HOLD_CONTROL)) {
            if (flywheel.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // encoder is still read
            }
            double volts = battery == null ? 0.0 : battery.getVoltage();
            holdPower = FlywheelOptions.holdControlPower(targetRpm, measuredRpm, flywheelPerMotor, volts);
            flywheel.setPower(holdPower);
            how = String.format(Locale.ROOT, "power %.2f%s", holdPower, holdPower >= 1.0 ? " FULL" : "");
        } else {
            flywheel.setVelocity(targetVelocity);
            how = "SDK velocity";
        }
        telemetryMirror.addData(FLYWHEEL, String.format(Locale.ROOT, "target %.0f, now %.0f, error %+.0f RPM, %s",
                targetRpm, measuredRpm, targetRpm - measuredRpm, how));
    }

    /**
     * FIRE_WAITS: holding X opens the servo once the flywheel is within 500 RPM of target, then keeps it
     * open (even through the dip of a shot) until X or the flywheel trigger is released. After an encoder
     * fault the speed can't be read, so X fires as before.
     */
    private boolean fireWaitsForSpeed(boolean fireHeld, TelemetryMirror telemetryMirror) {
        if (!fireHeld || !flywheelRunning) {
            fireLatched = false;
            return false;
        }
        if (!use_encoder) {
            telemetryMirror.addData("Fire", "encoder fault: fires without waiting");
            return true;
        }
        if (!fireLatched && FlywheelOptions.atFireSpeed(measuredFlywheelRpm(), targetFlywheelRpm())) {
            fireLatched = true;
        }
        if (!fireLatched) {
            telemetryMirror.addData("Fire", String.format(Locale.ROOT, "waiting for %.0f RPM",
                    Math.max(targetFlywheelRpm() - FlywheelOptions.FIRE_MARGIN_RPM, 0.0)));
        }
        return fireLatched;
    }

    /** Short command text for the BetaBot Cmd row: off, a target RPM, or a power percent. */
    public String flywheelCommandText() {
        if (!flywheelRunning) {
            return "off";
        }
        if (flywheel.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            return String.format(Locale.ROOT, "%+.0frpm", targetVelocity / FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION);
        }
        return BetaBotMotorPortTelemetry.percentText(flywheel.getPower()).trim();
    }

    public String flywheelReadout() {
        String command = "Off";
        if (flywheelRunning) {
            if (flywheel.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
                command = String.format(Locale.ROOT, "Cmd %+.0f RPM",
                        targetVelocity / FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION);
            } else {
                command = String.format(Locale.ROOT, "Cmd %+.0f%% power", flywheel.getPower() * 100);
            }
        }
        double ticksPerSecond = flywheel.getVelocity();
        if (flywheelRunning) {
            RobotLog.ii("BetaBotMechanisms", "flywheel command=%s encoder=%+.1f ticks/s position=%+d ticks",
                    command, ticksPerSecond, flywheel.getCurrentPosition());
        }
        double measuredRpm = ticksPerSecond / FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION;
        String speed = Double.isFinite(measuredRpm) ? String.format(Locale.ROOT, "%+.0f RPM", measuredRpm) : "RPM n/a";
        return command + " | Enc " + speed;
    }

    public boolean readyToFire(TelemetryMirror telemetryMirror) {
        // Compare targetVelocity to current velocity - when within tolerance, it's up to expected speed
        double error = Math.abs((targetVelocity - flywheel.getVelocity())/ targetVelocity);
        telemetryMirror.addData("Flywheel error", error);
        return error <= 0.1;
    }

    public void stopFlywheel(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(FLYWHEEL, STOPPED);
        //flywheel.setVelocity(0);
        flywheel.setPower(0);
    }

    public void startFlywheel(TelemetryMirror telemetryMirror, double power) {
        power = Range.clip(power, minFlywheelPower, maxFlywheelPower);  // com.qualcomm.robotcore.util.Range
        telemetryMirror.addData(FLYWHEEL, power);
        this.targetVelocity = power * flywheelSpeedRpm * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION * flywheelVelocitySign;
        telemetryMirror.addData("use_encoder",use_encoder);
        if (use_encoder) {
            telemetryMirror.addData("Target Velocity: ", targetVelocity);
            telemetryMirror.addData("Measured Velocity: ", flywheel.getVelocity());
            flywheel.setVelocity(targetVelocity);
        } else {
            telemetryMirror.addData("Target Power: ", power);
            flywheel.setPower(power);
            telemetryMirror.addData("Measured Power: ", flywheel.getPower());
        }
    }

    public void fire(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(SUBSYSTEM_NAME, FIRING);
        fireTime = firePeriodMs;
        fireServo.setPosition(fireUpPos);
    }

    public void reset(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(SUBSYSTEM_NAME, "reset");
        fireServo.setPosition(FiringServo.fireDownPos);
    }

    private boolean TELEOP_MODE = true;
    public Shooter withAutonomousMode(TelemetryMirror telemetryMirror) {
        enableAutonomousMode(telemetryMirror);
        return this;
    }

    private void enableAutonomousMode(TelemetryMirror telemetryMirror) {
        TELEOP_MODE = false;
    }
}
