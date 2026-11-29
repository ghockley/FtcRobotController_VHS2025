package org.firstinspires.ftc.teamcode.robot;

import java.util.EnumSet;

/**
 * Optional flywheel behaviors taken from Solomon's One Controller TeleOp (Nov 28 2026), rebuilt for our
 * Shooter. All options off = the original Shooter, unchanged. Our failsafes stay active in every mode.
 */
public class FlywheelOptions {

    public enum Option {
        /** Target set in real flywheel RPM (after this robot's sprockets): starts 3400, D-pad +/-100. */
        REAL_RPM("Speed in real flywheel RPM"),
        /** Full power below target; above it, hold power (battery-compensated), eased off when over. */
        HOLD_CONTROL("Full power below, hold above"),
        /** X opens the fire servo only once the flywheel is within 500 RPM of target. */
        FIRE_WAITS("Fire waits for speed");

        public final String label;

        Option(String label) {
            this.label = label;
        }
    }

    private final EnumSet<Option> on = EnumSet.noneOf(Option.class);

    public boolean isOn(Option option) {
        return on.contains(option);
    }

    public void set(Option option, boolean value) {
        if (value) {
            on.add(option);
        } else {
            on.remove(option);
        }
    }

    public void toggle(Option option) {
        set(option, !isOn(option));
    }

    public boolean anyOn() {
        return !on.isEmpty();
    }

    // ---------------- Solomon's numbers (true flywheel RPM unless marked motor) ----------------
    /** Keep the motor under this (goBILDA 6000 RPM motor with margin). */
    public static final double MOTOR_MAX_RPM = 5500;
    public static final double START_TARGET_RPM = 3400;
    /** Above FIRE_MARGIN_RPM so the servo can never open with the flywheel stopped. */
    public static final double MIN_TARGET_RPM = 1000;
    public static final double RPM_STEP = 100;
    public static final double FIRE_MARGIN_RPM = 500;
    /** Feedforward: motor power per MOTOR RPM at 12 V (1/6000 = the motor's free speed). */
    static final double KF = 1.0 / 6000.0;
    /** Power removed per flywheel RPM above target. */
    static final double KP = 0.0015;
    static final double NOMINAL_VOLTAGE = 12.0;

    /** Flywheel turns per motor turn: AlphaBot 10-tooth motor sprocket to 16-tooth flywheel; BetaBot direct. */
    public static double flywheelPerMotor(RobotBase.RobotId robot) {
        return robot == RobotBase.RobotId.ALPHABOT ? 10.0 / 16.0 : 1.0;
    }

    /** Highest target: motor max x gearing, rounded down to 100 (AlphaBot 3400, BetaBot 5500). */
    public static double maxTargetRpm(double flywheelPerMotor) {
        return Math.floor(MOTOR_MAX_RPM * flywheelPerMotor / 100.0 + 1e-9) * 100.0;
    }

    public static double clampTarget(double targetRpm, double flywheelPerMotor) {
        return Math.max(MIN_TARGET_RPM, Math.min(maxTargetRpm(flywheelPerMotor), targetRpm));
    }

    /**
     * Solomon's flywheel power: full power whenever it is below target (spin-up and recovery after a
     * shot); at or above target, the power that holds that speed, scaled up when the battery is low,
     * minus a little more the further above target it is. Never negative.
     */
    public static double holdControlPower(double targetRpm, double measuredRpm, double flywheelPerMotor,
                                          double batteryVolts) {
        double error = targetRpm - measuredRpm;   // positive = too slow
        if (error > 0) {
            return 1.0;
        }
        double voltageScale = batteryVolts > 1.0 ? NOMINAL_VOLTAGE / batteryVolts : 1.0;
        double motorTargetRpm = targetRpm / flywheelPerMotor;
        double power = motorTargetRpm * KF * voltageScale + KP * error;
        return Math.max(0.0, Math.min(1.0, power));
    }

    /** True once the flywheel is within FIRE_MARGIN_RPM of target. */
    public static boolean atFireSpeed(double measuredRpm, double targetRpm) {
        return measuredRpm >= Math.max(targetRpm - FIRE_MARGIN_RPM, 0.0);
    }
}
