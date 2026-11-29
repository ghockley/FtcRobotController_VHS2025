package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * ONE-CONTROLLER TELEOP (gamepad1 only)
 *
 *  Left stick ........ drive (robot-centric mecanum)
 *  Right stick X ..... turn
 *  Right trigger ..... intake + intake assistant at 100%
 *                      (released: intake runs backwards at 20% ONLY if idle-reverse is on)
 *  B (press) ......... toggle idle-reverse on/off (starts OFF)
 *  Left trigger ...... flywheel spins up to the target RPM while held
 *                      (starts at FLYWHEEL_TARGET_RPM, limited to FLYWHEEL_MIN_RPM..FLYWHEEL_MAX_RPM)
 *  D-pad up / down ... target TRUE flywheel RPM +100 / -100 (capped so the motor stays under MOTOR_MAX_RPM)
 *  D-pad right / left  drive speed -25% / +25% (starts 100%, min 25%, max 100%)
 *  X (hold) .......... launch servo opens once flywheel reaches (target - margin) RPM,
 *                      then stays open until X OR the left trigger is released
 *  A (press) ......... toggle both collect servos between their START and END angles
 *
 *  FLYWHEEL CONTROL
 *    Below target (any amount)  full power (spin-up, and instant recovery after a shot)
 *    At / above target ........ hold-speed power, eased down the further above target it is
 */
@TeleOp(name = "One Controller TeleOp", group = "Competition")
public class OneControllerTeleOp extends LinearOpMode {

    // =====================================================================
    //  SETTINGS - everything you might need to tune is up here
    // =====================================================================

    // --- Hardware names: must match your Robot Configuration EXACTLY ---
    static final String FRONT_LEFT_NAME   = "frontLeft";
    static final String FRONT_RIGHT_NAME  = "frontRight";
    static final String BACK_LEFT_NAME    = "backLeft";
    static final String BACK_RIGHT_NAME   = "backRight";
    static final String INTAKE_NAME       = "intake";
    static final String ASSIST_NAME       = "intakeAssistant";
    static final String FLYWHEEL_NAME     = "flywheel";
    static final String LAUNCH_SERVO_NAME   = "launch servo";
    static final String COLLECT_SERVO_NAME  = "collect servo";
    static final String COLLECT_SERVO2_NAME = "collect servo2";

    // --- Motor directions (change FORWARD <-> REVERSE after testing) ---
    static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction BACK_LEFT_DIR   = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction BACK_RIGHT_DIR  = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction INTAKE_DIR      = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction ASSIST_DIR      = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction FLYWHEEL_DIR    = DcMotorSimple.Direction.REVERSE;

    // --- Triggers ---
    static final double TRIGGER_THRESHOLD = 0.10;   // how far a trigger must be pressed to count as "held"

    // --- Intake ---
    static final double INTAKE_ACTIVE_POWER = 1.00;   // right trigger held (both motors)
    static final double INTAKE_IDLE_POWER   = -0.20;  // right trigger released (intake motor only)

    // --- Flywheel ---
    // TRUE flywheel RPM (after the sprocket ratio), not motor RPM.
    // Must be <= FLYWHEEL_MAX_RPM (3400 with the current sprockets) or it gets capped.
    // Lower targets leave more spare motor power, so the flywheel recovers faster after each shot.
    static final double FLYWHEEL_TARGET_RPM    = 3400;
    // Encoder ticks per revolution of the motor output shaft.
    //   goBILDA 5203 6000 RPM (1:1) ....... 28.0   <- default
    //   goBILDA 5203 1620 RPM (3.7:1) ..... 103.8
    //   goBILDA 5203 1150 RPM (5.2:1) ..... 145.1
    static final double FLYWHEEL_TICKS_PER_REV = 28.0;   // this is the MOTOR's encoder (before the chain)

    // Chain drive between the motor and the flywheel (number of teeth on each sprocket).
    static final double MOTOR_SPROCKET_TEETH    = 10;
    static final double FLYWHEEL_SPROCKET_TEETH = 16;
    // Flywheel RPM = motor RPM x this ratio.
    // 10 / 16 = 0.625, so the flywheel spins SLOWER than the motor (more torque).
    static final double MOTOR_TO_FLYWHEEL_RATIO = MOTOR_SPROCKET_TEETH / FLYWHEEL_SPROCKET_TEETH;
    // The motor must never be asked to go past this (the 6000 RPM goBILDA motor, capped lower for headroom).
    static final double MOTOR_MAX_RPM = 5500;
    // The launch servo may open once the flywheel reaches (target RPM - this margin).
    // Example: target 3400 and margin 500 -> servo can open at 2900 RPM and above.
    static final double FLYWHEEL_FIRE_MARGIN_RPM = 500;
    // D-pad up/down changes the target RPM by this much, within these limits.
    static final double FLYWHEEL_RPM_STEP = 100;
    // Must be > FLYWHEEL_FIRE_MARGIN_RPM, otherwise the servo could open with the flywheel stopped.
    static final double FLYWHEEL_MIN_RPM  = 1000;
    // MAX flywheel RPM = motor max x ratio, rounded DOWN to the nearest 100.
    // With the current 10 (motor) : 16 (flywheel) sprockets this is 3400 RPM (motor at 5500 RPM).
    static final double FLYWHEEL_MAX_RPM  = Math.floor(MOTOR_MAX_RPM * MOTOR_TO_FLYWHEEL_RATIO / 100.0 + 1e-9) * 100.0;

    // --- Flywheel speed controller (custom, replaces the SDK's built-in velocity PID) ---
    // Feedforward: motor power needed per MOTOR RPM at 12 V. 1/6000 = the motor's free speed.
    // TUNE THIS FIRST: if the flywheel settles BELOW target, raise it a little; ABOVE target, lower it.
    // (Watch "Flywheel power" and "Flywheel RPM (true)" on telemetry.)
    static final double FLYWHEEL_KF = 1.0 / 6000.0;
    // Proportional: how much power is REMOVED per flywheel RPM ABOVE target (eases it back down).
    // Bigger = pulls back to target faster after an overshoot.
    static final double FLYWHEEL_KP = 0.0015;
    // Whenever the flywheel is more than this many RPM BELOW target, it gets FULL power.
    // 0 = any amount below target -> full power. Raise slightly (e.g. 10-20) only if the
    // telemetry shows it flickering to FULL from sensor noise while sitting at target.
    static final double FLYWHEEL_FULL_POWER_BELOW_RPM = 0;
    // Battery voltage the feedforward was tuned at (power is scaled when the battery is lower).
    static final double NOMINAL_VOLTAGE = 12.0;

    // --- Drive speed (D-pad left/right) ---
    static final double DRIVE_SPEED_START = 1.00;   // 100%
    static final double DRIVE_SPEED_STEP  = 0.25;   // 25% per press
    static final double DRIVE_SPEED_MIN   = 0.25;   // never goes below 25%
    static final double DRIVE_SPEED_MAX   = 1.00;   // never goes above 100%

    // --- Drive ramping (stops wheel spin when starting / stopping) ---
    // How much wheel power can change PER SECOND. Lower = smoother but less responsive.
    //   ACCEL: power moving AWAY from zero (speeding up).  5.0 -> 0 to full in 0.2 s
    //   DECEL: power moving TOWARD zero (slowing down).    6.0 -> full to 0 in ~0.17 s
    // If the wheels slip, lower these. If the robot feels sluggish, raise them.
    static final double DRIVE_ACCEL_PER_SEC = 5.0;
    static final double DRIVE_DECEL_PER_SEC = 6.0;

    // --- Launch servo ---
    static final double LAUNCH_REST_POS = 0.45;
    static final double LAUNCH_FIRE_POS = 0.15;

    // --- Collect servos ---
    // Total travel of your servo in degrees. Position 1.0 = this many degrees.
    //   180 = standard 180-degree servo, 300 = goBILDA 2000-series torque/speed servo in servo mode
    static final double SERVO_RANGE_DEGREES = 300.0;
    // Each servo has its own start (closed) and end (open) angle in degrees.
    // These are measured in each servo's own direction (after the reverse is applied).
    static final double COLLECT1_START_DEG = 0.0;
    static final double COLLECT1_END_DEG   = 85.0;
    static final double COLLECT2_START_DEG = 130.0;
    static final double COLLECT2_END_DEG   = 40.0;

    // =====================================================================
    //  CODE
    // =====================================================================

    @Override
    public void runOpMode() {
        // ---- Map hardware ----
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        DcMotor backLeft   = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        DcMotor backRight  = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);
        DcMotor intake     = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        DcMotor assist     = hardwareMap.get(DcMotor.class, ASSIST_NAME);
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);

        Servo launchServo   = hardwareMap.get(Servo.class, LAUNCH_SERVO_NAME);
        Servo collectServo  = hardwareMap.get(Servo.class, COLLECT_SERVO_NAME);
        Servo collectServo2 = hardwareMap.get(Servo.class, COLLECT_SERVO2_NAME);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        // ---- Directions ----
        frontLeft.setDirection(FRONT_LEFT_DIR);
        backLeft.setDirection(BACK_LEFT_DIR);
        frontRight.setDirection(FRONT_RIGHT_DIR);
        backRight.setDirection(BACK_RIGHT_DIR);
        intake.setDirection(INTAKE_DIR);
        assist.setDirection(ASSIST_DIR);
        flywheel.setDirection(FLYWHEEL_DIR);

        // The collect servos are mounted mirrored, so one is reversed.
        // If they move in opposite directions, move this line to collectServo instead.
        collectServo2.setDirection(Servo.Direction.REVERSE);

        // ---- Motor modes ----
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        assist.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // We run our own speed controller, so the motor takes raw power.
        // The encoder is still read for velocity in this mode.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ---- Precompute servo positions and flywheel target ----
        double collect1StartPos = COLLECT1_START_DEG / SERVO_RANGE_DEGREES;
        double collect1EndPos   = COLLECT1_END_DEG / SERVO_RANGE_DEGREES;
        double collect2StartPos = COLLECT2_START_DEG / SERVO_RANGE_DEGREES;
        double collect2EndPos   = COLLECT2_END_DEG / SERVO_RANGE_DEGREES;
        // Starting target: rounded to the nearest 100 and kept within the allowed range.
        double targetRpm = Math.max(FLYWHEEL_MIN_RPM,
                Math.min(FLYWHEEL_MAX_RPM, Math.round(FLYWHEEL_TARGET_RPM / 100.0) * 100.0));
        // (changed live with D-pad up/down)
        double driveSpeed = DRIVE_SPEED_START;     // changed live with D-pad left/right

        boolean collectOpen = false;
        boolean lastA = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean lastDpadLeft = false;
        boolean lastDpadRight = false;
        boolean idleReverseOn = false;   // intake idle-reverse starts OFF; B toggles it
        boolean lastB = false;
        boolean launchOpen = false;   // once true, stays true until X (or the flywheel trigger) is released

        // ---- INIT: show live flywheel RPM (read-only, nothing is commanded to move) ----
        while (!isStarted() && !isStopRequested()) {
            double initRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV
                    * MOTOR_TO_FLYWHEEL_RATIO;   // true flywheel speed
            telemetry.addLine("Ready. Press START.");
            telemetry.addData("Flywheel RPM", "%.0f", initRpm);
            telemetry.addData("Start target RPM", "%.0f (max %.0f)", targetRpm, FLYWHEEL_MAX_RPM);
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---- Servos move to their starting positions only after PLAY is pressed ----
        launchServo.setPosition(LAUNCH_REST_POS);
        collectServo.setPosition(collect1StartPos);
        collectServo2.setPosition(collect2StartPos);

        // Current (ramped) power of each drive wheel
        double flPower = 0, blPower = 0, frPower = 0, brPower = 0;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {

            // Loop time for the drive ramp.
            double dt = loopTimer.seconds();
            loopTimer.reset();
            dt = Math.min(dt, 0.1);   // ignore a long hiccup so it can't cause a sudden jump

            // ================= D-PAD: TARGET RPM (up/down) AND DRIVE SPEED (left/right) =================
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;
            boolean dpadLeft = gamepad1.dpad_left;
            boolean dpadRight = gamepad1.dpad_right;

            if (dpadUp && !lastDpadUp)       targetRpm += FLYWHEEL_RPM_STEP;
            if (dpadDown && !lastDpadDown)   targetRpm -= FLYWHEEL_RPM_STEP;
            targetRpm = Math.max(FLYWHEEL_MIN_RPM, Math.min(FLYWHEEL_MAX_RPM, targetRpm));

            if (dpadRight && !lastDpadRight) driveSpeed -= DRIVE_SPEED_STEP;   // slower
            if (dpadLeft && !lastDpadLeft)   driveSpeed += DRIVE_SPEED_STEP;   // faster
            driveSpeed = Math.max(DRIVE_SPEED_MIN, Math.min(DRIVE_SPEED_MAX, driveSpeed));

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;
            lastDpadLeft = dpadLeft;
            lastDpadRight = dpadRight;

            // ================= DRIVE (robot-centric mecanum) =================
            double y  = -gamepad1.left_stick_y;          // forward is negative on the stick
            double x  = gamepad1.left_stick_x * 1.1;     // 1.1 counteracts imperfect strafing
            double rx = gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            double flTarget = (y + x + rx) / denominator * driveSpeed;
            double blTarget = (y - x + rx) / denominator * driveSpeed;
            double frTarget = (y - x - rx) / denominator * driveSpeed;
            double brTarget = (y + x - rx) / denominator * driveSpeed;

            // Ramp each wheel toward its target instead of jumping straight there.
            flPower = rampToward(flPower, flTarget, dt);
            blPower = rampToward(blPower, blTarget, dt);
            frPower = rampToward(frPower, frTarget, dt);
            brPower = rampToward(brPower, brTarget, dt);

            frontLeft.setPower(flPower);
            backLeft.setPower(blPower);
            frontRight.setPower(frPower);
            backRight.setPower(brPower);

            // ================= INTAKE (right trigger) =================
            boolean bPressed = gamepad1.b;
            if (bPressed && !lastB) {          // only on the moment B goes down
                idleReverseOn = !idleReverseOn;
            }
            lastB = bPressed;

            boolean intakeHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (intakeHeld) {
                intake.setPower(INTAKE_ACTIVE_POWER);
                assist.setPower(INTAKE_ACTIVE_POWER);
            } else {
                intake.setPower(idleReverseOn ? INTAKE_IDLE_POWER : 0);
                assist.setPower(0);
            }

            // ================= FLYWHEEL (left trigger) =================
            boolean flywheelHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            double motorTargetRpm = targetRpm / MOTOR_TO_FLYWHEEL_RATIO;   // what the motor must do
            double flywheelFireRpm = Math.max(targetRpm - FLYWHEEL_FIRE_MARGIN_RPM, 0);

            // Measure first, then decide power.
            double motorRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
            double flywheelRpm = motorRpm * MOTOR_TO_FLYWHEEL_RATIO;   // true flywheel speed
            double error = targetRpm - flywheelRpm;                     // positive = too slow

            double flywheelPower;
            boolean flywheelFullPower = false;
            if (!flywheelHeld) {
                flywheelPower = 0;
            } else if (error > FLYWHEEL_FULL_POWER_BELOW_RPM) {
                // BELOW target (spin-up, or a dip from a shot): dump full power in.
                flywheelFullPower = true;
                flywheelPower = 1.0;
            } else {
                // AT or ABOVE target: hold-speed power, minus a bit more the further above target it is.
                double voltage = battery.getVoltage();
                double voltageScale = voltage > 1.0 ? NOMINAL_VOLTAGE / voltage : 1.0;
                double feedforward = motorTargetRpm * FLYWHEEL_KF * voltageScale;
                flywheelPower = feedforward + FLYWHEEL_KP * error;   // error is <= 0 here
                flywheelPower = Math.max(0, Math.min(1.0, flywheelPower));   // never drive it backwards
            }
            flywheel.setPower(flywheelPower);

            boolean flywheelReady = flywheelHeld && flywheelRpm >= flywheelFireRpm;

            // ================= LAUNCH SERVO =================
            // Holding X: opens as soon as the flywheel reaches the fire RPM, then STAYS open
            // (even if the RPM dips) until X or the flywheel trigger is released.
            if (!gamepad1.x || !flywheelHeld) {
                launchOpen = false;
            } else if (flywheelReady) {
                launchOpen = true;
            }
            launchServo.setPosition(launchOpen ? LAUNCH_FIRE_POS : LAUNCH_REST_POS);

            // ================= COLLECT SERVOS (press A to toggle) =================
            boolean aPressed = gamepad1.a;
            if (aPressed && !lastA) {          // only on the moment A goes down
                collectOpen = !collectOpen;
            }
            lastA = aPressed;

            collectServo.setPosition(collectOpen ? collect1EndPos : collect1StartPos);
            collectServo2.setPosition(collectOpen ? collect2EndPos : collect2StartPos);

            // ================= TELEMETRY =================
            telemetry.addData("Flywheel RPM (true)", "%.0f", flywheelRpm);
            telemetry.addData("Target RPM (D-pad up/down)", "%.0f", targetRpm);
            telemetry.addData("Flywheel error", "%.0f", error);
            telemetry.addData("Flywheel power", "%.2f %s", flywheelPower,
                    flywheelFullPower ? "(FULL)" : "");
            telemetry.addData("Motor RPM (limit)", "%.0f (%.0f)", motorRpm, MOTOR_MAX_RPM);
            telemetry.addData("Drive speed (D-pad left/right)", "%.0f%%", driveSpeed * 100);
            telemetry.addData("Fire RPM (opens at)", "%.0f", flywheelFireRpm);
            telemetry.addData("Ready to fire", flywheelReady);
            telemetry.addData("Launch servo open", launchOpen);
            telemetry.addData("Intake active", intakeHeld);
            telemetry.addData("Intake idle-reverse (B)", idleReverseOn ? "ON" : "OFF");
            telemetry.addData("Collect servos open", collectOpen);
            telemetry.update();
        }

        // ---- Safety stop ----
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        assist.setPower(0);
        flywheel.setPower(0);
    }

    /**
     * Moves {@code current} toward {@code target}, limited by the accel/decel rate.
     * Moving away from zero (speeding up) uses DRIVE_ACCEL_PER_SEC;
     * moving toward zero (slowing down, or reversing through zero) uses DRIVE_DECEL_PER_SEC.
     */
    private static double rampToward(double current, double target, double dt) {
        double delta = target - current;
        boolean slowingDown = current != 0
                && (Math.abs(target) < Math.abs(current) || target * current < 0);
        double maxStep = (slowingDown ? DRIVE_DECEL_PER_SEC : DRIVE_ACCEL_PER_SEC) * dt;
        if (Math.abs(delta) <= maxStep) return target;
        return current + Math.signum(delta) * maxStep;
    }
}
