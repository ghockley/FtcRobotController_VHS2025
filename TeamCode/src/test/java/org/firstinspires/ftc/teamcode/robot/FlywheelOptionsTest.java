package org.firstinspires.ftc.teamcode.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.jupiter.api.Test;

/** Solomon's flywheel options, rebuilt in our Shooter. All off must leave the Shooter as it was. */
class FlywheelOptionsTest {
    private static final double TPS_PER_RPM = 28.0 / 60.0;
    private static final double ALPHA = 10.0 / 16.0;

    @Test
    void gearingAndLimitsPerRobot() {
        assertEquals(ALPHA, FlywheelOptions.flywheelPerMotor(RobotBase.RobotId.ALPHABOT), 1e-12);
        assertEquals(1.0, FlywheelOptions.flywheelPerMotor(RobotBase.RobotId.BETABOT), 1e-12);
        assertEquals(3400, FlywheelOptions.maxTargetRpm(ALPHA), 1e-9);   // motor 5500 x 0.625 = 3437
        assertEquals(5500, FlywheelOptions.maxTargetRpm(1.0), 1e-9);
        assertEquals(3400, FlywheelOptions.clampTarget(3500, ALPHA), 1e-9);
        assertEquals(1000, FlywheelOptions.clampTarget(900, 1.0), 1e-9);
    }

    @Test
    void holdControlIsFullBelowTargetAndHoldsAtTarget() {
        assertEquals(1.0, FlywheelOptions.holdControlPower(3400, 3399, ALPHA, 12.0), 1e-12);
        // At target on AlphaBot: motor 5440 RPM / 6000 = 0.907 at 12 V.
        assertEquals(5440.0 / 6000.0, FlywheelOptions.holdControlPower(3400, 3400, ALPHA, 12.0), 1e-9);
        // Low battery: more power for the same speed.
        assertEquals(5440.0 / 6000.0 * 12.0 / 11.0, FlywheelOptions.holdControlPower(3400, 3400, ALPHA, 11.0), 1e-9);
        // 100 RPM over: 0.15 less.
        assertEquals(5440.0 / 6000.0 - 0.15, FlywheelOptions.holdControlPower(3400, 3500, ALPHA, 12.0), 1e-9);
        // Never backwards.
        assertEquals(0.0, FlywheelOptions.holdControlPower(1000, 3000, 1.0, 12.0), 1e-12);
    }

    @Test
    void fireSpeedIsTargetMinus500() {
        assertFalse(FlywheelOptions.atFireSpeed(2899, 3400));
        assertTrue(FlywheelOptions.atFireSpeed(2900, 3400));
    }

    // ---------------- the Shooter itself, with the failsafe test's fake motor and servo ----------------

    private final ShooterFlywheelFailsafeTest.FakeFlywheel motor = new ShooterFlywheelFailsafeTest.FakeFlywheel();
    private final ShooterFlywheelFailsafeTest.FakeServo servo = new ShooterFlywheelFailsafeTest.FakeServo();
    private final ShooterFlywheelFailsafeTest.SilentMirror telemetry = new ShooterFlywheelFailsafeTest.SilentMirror();

    private static Gamepad pad(boolean flywheel, boolean fire) {
        Gamepad gamepad = new Gamepad();
        gamepad.left_trigger = flywheel ? 1f : 0f;
        gamepad.x = fire;
        return gamepad;
    }

    @Test
    void allOptionsOffRunsTheOriginalShooter() {
        Shooter shooter = new Shooter(motor, servo, RobotBase.RobotId.BETABOT);
        shooter.run(pad(true, true), telemetry);
        assertEquals(0.77 * 4414 * TPS_PER_RPM, motor.commandedVelocity, 1e-9);   // SDK velocity, 77% of 4414
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.mode);
        assertEquals(0.15, servo.position, 1e-12);   // fires at once, as before
    }

    @Test
    void realRpmUsesEachRobotsSprockets() {
        FlywheelOptions options = new FlywheelOptions();
        options.set(FlywheelOptions.Option.REAL_RPM, true);
        Shooter alpha = new Shooter(motor, servo, RobotBase.RobotId.ALPHABOT);
        alpha.setOptions(options);
        alpha.run(pad(true, false), telemetry);
        // 3400 flywheel RPM on 10:16 = 5440 motor RPM; AlphaBot's encoder counts negative.
        assertEquals(-3400 / ALPHA * TPS_PER_RPM, motor.commandedVelocity, 1e-6);

        ShooterFlywheelFailsafeTest.FakeFlywheel betaMotor = new ShooterFlywheelFailsafeTest.FakeFlywheel();
        Shooter beta = new Shooter(betaMotor, servo, RobotBase.RobotId.BETABOT);
        beta.setOptions(options);
        beta.run(pad(true, false), telemetry);
        assertEquals(3400 * TPS_PER_RPM, betaMotor.commandedVelocity, 1e-6);
    }

    @Test
    void holdControlDrivesRawPower() {
        FlywheelOptions options = new FlywheelOptions();
        options.set(FlywheelOptions.Option.HOLD_CONTROL, true);
        Shooter shooter = new Shooter(motor, servo, RobotBase.RobotId.BETABOT);
        shooter.setOptions(options);
        motor.velocity = 0;
        shooter.run(pad(true, false), telemetry);
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode);
        assertEquals(1.0, motor.commandedPower, 1e-12);   // below target: full power
    }

    @Test
    void fireWaitsForSpeedThenStaysOpenUntilReleased() {
        FlywheelOptions options = new FlywheelOptions();
        options.set(FlywheelOptions.Option.FIRE_WAITS, true);
        Shooter shooter = new Shooter(motor, servo, RobotBase.RobotId.BETABOT);
        shooter.setOptions(options);
        double target = 0.77 * 4414;                       // BetaBot direct: flywheel = motor
        motor.velocity = (target - 600) * TPS_PER_RPM;     // too slow
        shooter.run(pad(true, true), telemetry);
        assertEquals(0.45, servo.position, 1e-12);         // still closed
        motor.velocity = (target - 400) * TPS_PER_RPM;     // close enough
        shooter.run(pad(true, true), telemetry);
        assertEquals(0.15, servo.position, 1e-12);         // open
        motor.velocity = (target - 900) * TPS_PER_RPM;     // the shot's dip
        shooter.run(pad(true, true), telemetry);
        assertEquals(0.15, servo.position, 1e-12);         // stays open while X is held
    }
}
