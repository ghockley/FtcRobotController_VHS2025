package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.List;
import java.util.Locale;

public class ThreeWheelTuner extends Procedure {
    static final String DIAGNOSTIC_TAG = "PedroCal";
    private static ThreeWheelCapture savedCapture;

    private static String leftEncoderName = RobotConstants.EncoderWheel.LEFT;
    private static String rightEncoderName = RobotConstants.EncoderWheel.RIGHT;
    private static String strafeEncoderName = RobotConstants.EncoderWheel.CENTER;
    private static String frontLeftName = RobotConstants.Wheel.FRONT_LEFT;
    private static String backLeftName = RobotConstants.Wheel.BACK_LEFT;
    private static String frontRightName = RobotConstants.Wheel.FRONT_RIGHT;
    private static String backRightName = RobotConstants.Wheel.BACK_RIGHT;


    public ThreeWheelTuner() {
        super("Three Wheel Tuner", "Tune three odometry pods");
    }

    @Override
    public void run() throws InterruptedException {
        synchronized (ThreeWheelTuner.class) {
            runSession();
        }
    }

    private void runSession() throws InterruptedException {
        String profile = new RobotConfigFileManager(AppUtil.getInstance().getRootActivity())
                .getActiveConfig().getName();
        ThreeWheelCapture capture = chooseCapture(profile);
        if (capture == null) {
            return;
        }
        savedCapture = capture;
        leftEncoderName = capture.ports.get(0);
        rightEncoderName = capture.ports.get(1);
        strafeEncoderName = capture.ports.get(2);
        frontLeftName = capture.ports.get(3);
        backLeftName = capture.ports.get(4);
        frontRightName = capture.ports.get(5);
        backRightName = capture.ports.get(6);

        ResolutionMeasurement left = readPush(capture, ThreeWheelCapture.Push.LEFT, leftEncoderName);
        if (left == null) {
            return;
        }
        ResolutionMeasurement right = readPush(capture, ThreeWheelCapture.Push.RIGHT, rightEncoderName);
        if (right == null) {
            return;
        }
        ResolutionMeasurement strafe = readPush(capture, ThreeWheelCapture.Push.STRAFE, strafeEncoderName);
        if (strafe == null) {
            return;
        }

        String resolutionProblem = ThreeWheelChecks.tpiFlaw(
                leftEncoderName, rightEncoderName, strafeEncoderName, left, right, strafe);
        if (resolutionProblem != null) {
            abortWithLog(resolutionProblem);
            return;
        }

        double leftTicksPerInch = left.ticksPerInch;
        double rightTicksPerInch = right.ticksPerInch;
        double strafeTicksPerInch = strafe.ticksPerInch;
        double forwardTicksPerInch = 2.0 / (1.0 / leftTicksPerInch + 1.0 / rightTicksPerInch);

        double forward = 1.0 / forwardTicksPerInch;
        double lateral = 1.0 / strafeTicksPerInch;

        if (capture.leftOffsets == null) {
            capture.leftOffsets = readOffset(true, forward, lateral, left, right, strafe);
        }
        if (capture.leftOffsets == null) {
            return;
        }
        if (capture.rightOffsets == null) {
            capture.rightOffsets = readOffset(false, forward, lateral, left, right, strafe);
        }
        if (capture.rightOffsets == null) {
            return;
        }

        List<Double> leftOffsets = capture.leftOffsets;
        List<Double> rightOffsets = capture.rightOffsets;
        String offsetProblem = ThreeWheelChecks.offsetStageFlaw(leftOffsets, rightOffsets);
        if (offsetProblem != null) {
            abortWithLog(offsetProblem);
            return;
        }

        ThreeWheelConfig config = config(true, forward, lateral,
                left.direction, right.direction, strafe.direction);
        config.leftPodY.set(leftOffsets.get(0));
        config.rightPodY.set(rightOffsets.get(0));
        config.turnTicksToRadians.set(forward);

        if (capture.turn == null) {
            capture.turn = readTurn(config, forward);
        }
        if (capture.turn == null) {
            return;
        }
        double turn = capture.turn;

        double strafeX = (leftOffsets.get(1) + rightOffsets.get(1)) / 2.0 * turn / lateral;

        String geometryProblem = ThreeWheelChecks.geometryFlaw(strafeX, leftOffsets.get(0), rightOffsets.get(0),
                capture.podSeparation, capture.strafePodDistance);
        if (geometryProblem != null) {
            abortWithLog(geometryProblem);
            return;
        }

        result("leftEncoderName", leftEncoderName);
        result("rightEncoderName", rightEncoderName);
        result("strafeEncoderName", strafeEncoderName);
        result("leftPodY", leftOffsets.get(0));
        result("rightPodY", rightOffsets.get(0));
        result("strafePodX", strafeX);
        result("leftTicksPerInch", leftTicksPerInch);
        result("rightTicksPerInch", rightTicksPerInch);
        result("forwardTicksPerInch", forwardTicksPerInch);
        result("strafeTicksPerInch", strafeTicksPerInch);
        result("forwardTicksToInches", forward);
        result("strafeTicksToInches", lateral);
        result("turnTicksToRadians", turn);
        result("leftEncoderDirection", direction(left.direction));
        result("rightEncoderDirection", direction(right.direction));
        result("strafeEncoderDirection", direction(strafe.direction));
        result("podSeparation", Math.abs(leftOffsets.get(0) - rightOffsets.get(0)));
        result("turnToForwardRatio", turn / forward);
        result("offsetStageStrafeTravel", (leftOffsets.get(1) + rightOffsets.get(1)) / 2.0);

        code(Language.JAVA,
                "public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {\n" +
                        "    c.leftEncoderName.set(\"" + leftEncoderName + "\");\n" +
                        "    c.rightEncoderName.set(\"" + rightEncoderName + "\");\n" +
                        "    c.strafeEncoderName.set(\"" + strafeEncoderName + "\");\n" +
                        "    c.leftPodY.set(" + leftOffsets.get(0) + ");\n" +
                        "    c.rightPodY.set(" + rightOffsets.get(0) + ");\n" +
                        "    c.strafePodX.set(" + strafeX + ");\n" +
                        "    c.forwardTicksToInches.set(" + forward + ");\n" +
                        "    c.strafeTicksToInches.set(" + lateral + ");\n" +
                        "    c.turnTicksToRadians.set(" + turn + ");\n" +
                        "    c.leftEncoderDirection.set(" + direction(left.direction) + ");\n" +
                        "    c.rightEncoderDirection.set(" + direction(right.direction) + ");\n" +
                        "    c.strafeEncoderDirection.set(" + direction(strafe.direction) + ");\n" +
                        "});");
    }

    private void abortWithLog(String reason) throws InterruptedException {
        RobotLog.ww(DIAGNOSTIC_TAG, "ABORT %s", reason);
        abort(reason);
    }

    private enum ResumeAction {
        @DisplayName("Continue with saved measurements") RESUME,
        @DisplayName("Redo only the left forward push") LEFT,
        @DisplayName("Redo only the right forward push") RIGHT,
        @DisplayName("Redo only the strafe push") STRAFE,
        @DisplayName("Redo the offsets and turn") ROTATIONS,
        @DisplayName("Start a new calibration") NEW_SETUP
    }

    private ThreeWheelCapture chooseCapture(String profile) throws InterruptedException {
        ThreeWheelCapture capture = savedCapture;
        if (capture == null || !capture.canResume(profile)) {
            return readSetup(profile);
        }

        Inputs resume = inputs("Resume Three Wheel Tuning", capture.summary()
                + "\nSaved readings will be reused. Retaking a push also requires fresh offsets and turn.");
        Inputs.Field<ResumeAction> choice = resume.e("Resume or repeat", ResumeAction.class)
                .withDefault(ResumeAction.RESUME);
        awaitInputs(resume);
        switch (choice.get()) {
            case LEFT:
                capture.repeatPush(ThreeWheelCapture.Push.LEFT);
                break;
            case RIGHT:
                capture.repeatPush(ThreeWheelCapture.Push.RIGHT);
                break;
            case STRAFE:
                capture.repeatPush(ThreeWheelCapture.Push.STRAFE);
                break;
            case ROTATIONS:
                capture.forgetRotations();
                break;
            case NEW_SETUP:
                return readSetup(profile);
            default:
                break;
        }
        return capture;
    }

    private ThreeWheelCapture readSetup(String profile) throws InterruptedException {
        Inputs setup = inputs("Encoder Setup",
                "Set the motor ports that the three odometry encoders are plugged into.");
        Inputs.Field<String> leftEncoder = setup.s("Left Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.LEFT);
        Inputs.Field<String> rightEncoder = setup.s("Right Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.RIGHT);
        Inputs.Field<String> strafeEncoder = setup.s("Strafe Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.CENTER);
        Inputs.Field<String> frontLeft = setup.s("Front Left Drive Motor Name").withDefault(RobotConstants.Wheel.FRONT_LEFT);
        Inputs.Field<String> backLeft = setup.s("Back Left Drive Motor Name").withDefault(RobotConstants.Wheel.BACK_LEFT);
        Inputs.Field<String> frontRight = setup.s("Front Right Drive Motor Name").withDefault(RobotConstants.Wheel.FRONT_RIGHT);
        Inputs.Field<String> backRight = setup.s("Back Right Drive Motor Name").withDefault(RobotConstants.Wheel.BACK_RIGHT);
        awaitInputs(setup);

        Inputs resolution = inputs("Encoder Resolution Identification",
                "Set a positive push distance in inches. Keep the robot straight during each push.");
        Inputs.Field<Double> distance = resolution.d("Distance").withDefault(48.0);
        awaitInputs(resolution);
        if (!Double.isFinite(distance.get()) || distance.get() <= 0.0) {
            abortWithLog("Enter a positive distance in inches.");
            return null;
        }

        Inputs reference = inputs("Physical Reference Measurements",
                "Tape-measured values used to sanity check the results. Leave 0 to skip a check.");
        Inputs.Field<Double> podSeparation = reference.d("Distance between left and right pods (inches)").withDefault(0.0);
        Inputs.Field<Double> strafePodDistance = reference.d("Strafe pod distance from robot center (inches)").withDefault(0.0);
        awaitInputs(reference);

        return new ThreeWheelCapture(profile, List.of(leftEncoder.get(), rightEncoder.get(),
                strafeEncoder.get(), frontLeft.get(), backLeft.get(), frontRight.get(), backRight.get()),
                distance.get(), podSeparation.get(), strafePodDistance.get());
    }

    private ResolutionMeasurement readPush(ThreeWheelCapture capture, ThreeWheelCapture.Push stage,
                                           String encoderName) throws InterruptedException {
        ResolutionMeasurement previous = capture.push(stage);
        if (previous != null) {
            return previous;
        }

        ResolutionMeasurement measured = runOpMode(new ThreeWheelResolution(stage.label, capture.distance));
        if (measured == null) {
            abortWithLog(stage.label + " stage ended without a nonzero measurement. "
                    + "Raw ticks are on the Driver Hub under Pedro Tuning. Stop moving before pressing Stop.");
            return null;
        }
        String problem = ThreeWheelChecks.resolutionFlaw(stage.label, encoderName, measured, capture.distance);
        if (problem != null) {
            abortWithLog(problem);
            return null;
        }

        review(stage.label + " push", ThreeWheelCapture.describePush(measured, capture.distance));
        capture.savePush(stage, measured);
        return measured;
    }

    private List<Double> readOffset(boolean leftSide, double forward, double lateral,
                                    ResolutionMeasurement left, ResolutionMeasurement right,
                                    ResolutionMeasurement strafe) throws InterruptedException {
        String side = leftSide ? "Left" : "Right";
        List<Double> measured = runOpMode(new ThreeWheelOffsets(
                leftSide, forward, lateral, left.direction, right.direction, strafe.direction));
        if (measured == null) {
            abortWithLog(side + " stage ended without parallel pod travel. Rotate 180 degrees CCW, then press Stop.");
            return null;
        }
        review(side + " pod offset", ThreeWheelCapture.describeOffset(measured));
        return measured;
    }

    private Double readTurn(ThreeWheelConfig config, double forward) throws InterruptedException {
        ThreeWheelTurn stage = new ThreeWheelTurn(config);
        Double measured = runOpMode(stage);
        if (measured == null) {
            String sample = stage.reportedDegrees == null
                    ? "No heading sample was captured."
                    : String.format(Locale.ROOT, "Final measured heading: %+.1f°.", stage.reportedDegrees);
            abortWithLog("Turn stage ended without positive rotation. " + sample
                    + " Rotate 360 degrees counterclockwise, then press Stop.");
            return null;
        }
        String problem = ThreeWheelChecks.turnFlaw(measured, forward);
        if (problem != null) {
            abortWithLog(problem + String.format(Locale.ROOT,
                    " Final measured heading: %+.1f°.", stage.reportedDegrees));
            return null;
        }
        review("turn multiplier", String.format(Locale.ROOT,
                "Measured heading %+.1f° for a 360° physical turn · multiplier %.8f",
                stage.reportedDegrees, measured));
        return measured;
    }

    private void review(String stage, String reading) throws InterruptedException {
        confirmation("Review: " + stage, reading + "\n\nContinue saves this reading. "
                + "Abort and reopen Three Wheel Tuner to keep the earlier saved readings.");
        if (Thread.currentThread().isInterrupted()) {
            throw new InterruptedException();
        }
        RobotLog.ii(DIAGNOSTIC_TAG, "SAVED %s: %s", stage, reading);
    }

    static String direction(double direction) {
        return direction == Encoder.REVERSE ? "Encoder.REVERSE" : "Encoder.FORWARD";
    }

    static ThreeWheelConfig config(boolean left, double forward, double strafe,
                                   double leftDirection, double rightDirection, double strafeDirection) {
        return new ThreeWheelConfig(c -> {
            c.leftEncoderName.set(leftEncoderName);
            c.rightEncoderName.set(rightEncoderName);
            c.strafeEncoderName.set(strafeEncoderName);
            c.leftPodY.set(left ? 0.0 : 1.0);
            c.rightPodY.set(left ? -1.0 : 0.0);
            c.strafePodX.set(0.0);
            c.forwardTicksToInches.set(forward);
            c.strafeTicksToInches.set(strafe);
            c.turnTicksToRadians.set(0.0);
            c.leftEncoderDirection.set(leftDirection);
            c.rightEncoderDirection.set(rightDirection);
            c.strafeEncoderDirection.set(strafeDirection);
        });
    }

    static ThreeWheelLocalizer localizer(HardwareMap map, ThreeWheelConfig config) {
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        for (String name : new String[]{frontLeftName, backLeftName, frontRightName, backRightName}) {
            DcMotorEx motor = map.tryGet(DcMotorEx.class, name);
            if (motor == null) {
                continue;
            }
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        return new ThreeWheelLocalizer(map, config);
    }
}

class ThreeWheelResolution extends TuningOpMode<ResolutionMeasurement> {
    private static final long DISPLAY_INTERVAL_NS = 250_000_000L;
    private static final long LOG_INTERVAL_NS = 1_000_000_000L;

    private final String pod;
    private final double distance;

    ThreeWheelResolution(String pod, double distance) {
        super(pod + " Encoder Resolution and Direction",
                "After Start, push the robot " + (pod.equals("Strafe") ? "left " : "forward ") +
                        distance + " inches exactly without turning. Stop moving, press Stop to save this measurement.", true);
        this.pod = pod;
        this.distance = distance;
    }

    @Override
    protected ResolutionMeasurement runTuningOpMode() {
        try {
            return measureResolution();
        } catch (RuntimeException e) {
            RobotLog.ee(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s EXCEPTION %s", pod, e.toString());
            throw e;
        }
    }

    private ResolutionMeasurement measureResolution() {
        ThreeWheelConfig config = ThreeWheelTuner.config(!pod.equals("Right"), 1.0, 1.0,
                Encoder.FORWARD, Encoder.FORWARD, Encoder.FORWARD);
        String leftName = config.leftEncoderName.get();
        String rightName = config.rightEncoderName.get();
        String strafeName = config.strafeEncoderName.get();
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s INIT distance=%.2f in L=%s R=%s S=%s",
                pod, distance, leftName, rightName, strafeName);

        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        DcMotorEx left = hardwareMap.get(DcMotorEx.class, leftName);
        DcMotorEx right = hardwareMap.get(DcMotorEx.class, rightName);
        DcMotorEx strafe = hardwareMap.get(DcMotorEx.class, strafeName);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s PORTS L=%s R=%s S=%s",
                pod, left.getConnectionInfo(), right.getConnectionInfo(), strafe.getConnectionInfo());

        long[] initialTicks = rawTicks(left, right, strafe);
        showSamples("Press START", new long[3], null, 0);
        waitForStart();
        if (isStopRequested()) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s NO_SAMPLE stopped before sampling began", pod);
            return null;
        }

        long[] startTicks = rawTicks(left, right, strafe);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s START raw=L%d R%d S%d sinceInit=L%+d R%+d S%+d",
                pod, startTicks[0], startTicks[1], startTicks[2],
                startTicks[0] - initialTicks[0], startTicks[1] - initialTicks[1], startTicks[2] - initialTicks[2]);

        Pose position = null;
        Pose lastDisplayedPosition = new Pose(0, 0);
        int samples = 0;
        long[] liveDelta = new long[3];
        long startedAt = System.nanoTime();
        long nextDisplay = startedAt;
        long nextLog = startedAt;
        while (!isStopRequested()) {
            localizer.update();
            if (isStopRequested()) {
                break;
            }
            position = localizer.pose();
            samples++;

            // Use a low rate for independent hardware reads so the original localizer remains in control.
            long now = System.nanoTime();
            if (now - nextDisplay >= 0) {
                liveDelta = deltaFrom(rawTicks(left, right, strafe), startTicks);
                lastDisplayedPosition = position;
                showSamples(pod.equals("Strafe") ? "Push left, then STOP" : "Push forward, then STOP",
                        liveDelta, position, samples);
                nextDisplay = now + DISPLAY_INTERVAL_NS;
            }
            if (now - nextLog >= 0) {
                RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG,
                        "%s SAMPLE n=%d rawDelta=L%+d R%+d S%+d pedroX=%+.2f pedroY=%+.2f",
                        pod, samples, liveDelta[0], liveDelta[1], liveDelta[2], position.x(), position.y());
                nextLog = now + LOG_INTERVAL_NS;
            }
        }

        long elapsedMs = (System.nanoTime() - startedAt) / 1_000_000L;
        if (position == null) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s NO_SAMPLE after START elapsedMs=%d", pod, elapsedMs);
            return null;
        }

        boolean isStrafe = pod.equals("Strafe");
        double primary = isStrafe ? position.y() : position.x();
        double cross = isStrafe ? position.x() : position.y();
        double livePrimary = isStrafe ? lastDisplayedPosition.y() : lastDisplayedPosition.x();
        double liveCross = isStrafe ? lastDisplayedPosition.x() : lastDisplayedPosition.y();
        int primaryEncoder = isStrafe ? 2 : pod.equals("Right") ? 1 : 0;
        ResolutionMeasurement measured = ThreeWheelChecks.resolutionAtStop(
                distance, primary, cross, livePrimary, liveCross, liveDelta[primaryEncoder]);
        if (measured != null && primary == 0.0) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG,
                    "%s STOP_SAMPLE_RESET preserving live primary=%+.2f raw=%+d",
                    pod, measured.primaryTicks, liveDelta[primaryEncoder]);
        }
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG,
                "%s END n=%d ms=%d lastRawDelta=L%+d R%+d S%+d primary=%+.2f cross=%+.2f result=%s",
                pod, samples, elapsedMs, liveDelta[0], liveDelta[1], liveDelta[2],
                measured == null ? primary : measured.primaryTicks,
                measured == null ? cross : measured.crossTicks,
                measured == null ? "ZERO_NET" : "MEASURED");
        return measured;
    }

    private void showSamples(String state, long[] rawDelta, Pose position, int samples) {
        telemetry.addData("Stage", "%s %.0f in", pod, distance);
        telemetry.addData("Action", state);
        telemetry.addData("Raw ticks", "L%+7d R%+7d S%+7d", rawDelta[0], rawDelta[1], rawDelta[2]);
        telemetry.addData("Pedro ticks", "X%+9.1f Y%+9.1f",
                position == null ? 0.0 : position.x(), position == null ? 0.0 : position.y());
        telemetry.addData("Samples", samples);
        telemetry.update();
    }

    private static long[] rawTicks(DcMotorEx left, DcMotorEx right, DcMotorEx strafe) {
        return new long[]{rawPosition(left), rawPosition(right), rawPosition(strafe)};
    }

    private static long rawPosition(DcMotorEx motor) {
        long position = motor.getCurrentPosition();
        return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -position : position;
    }

    private static long[] deltaFrom(long[] now, long[] start) {
        return new long[]{now[0] - start[0], now[1] - start[1], now[2] - start[2]};
    }
}


class ThreeWheelOffsets extends TuningOpMode<List<Double>> {

    boolean left;
    double forward;
    double strafe;
    double leftDirection;
    double rightDirection;
    double strafeDirection;

    ThreeWheelOffsets(boolean left, double forward, double strafe,
                      double leftDirection, double rightDirection, double strafeDirection) {
        super((left ? "Left" : "Right") + " Pod Offset Identification",
                "After Start, rotate exactly 180 degrees counterclockwise about the robot center. " +
                        "Keep that center fixed. Stop moving, press Stop to save this measurement.", true);
        this.left = left;
        this.forward = forward;
        this.strafe = strafe;
        this.leftDirection = leftDirection;
        this.rightDirection = rightDirection;
        this.strafeDirection = strafeDirection;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        ThreeWheelConfig config = ThreeWheelTuner.config(left, forward, strafe,
                leftDirection, rightDirection, strafeDirection);
        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        localizer.update();
        Pose position = null;

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();
        }

        if (position == null) {
            return null;
        }
        return List.of(-position.x() / Math.PI, position.y() / Math.PI);
    }
}

class ThreeWheelTurn extends TuningOpMode<Double> {
    private final ThreeWheelConfig config;
    Double reportedDegrees;

    ThreeWheelTurn(ThreeWheelConfig config) {
        super("Turn Multiplier Identification",
                "After Start, rotate exactly 360 degrees counterclockwise. "
                        + "Stop moving, press Stop to save this measurement.", true);
        this.config = config;
    }

    @Override
    protected Double runTuningOpMode() {
        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        localizer.update();
        double startHeading = localizer.getTotalHeading();
        Double turned = null;
        long nextDisplay = System.nanoTime();

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            if (isStopRequested()) {
                break;
            }
            turned = localizer.getTotalHeading() - startHeading;
            long now = System.nanoTime();
            if (now >= nextDisplay) {
                telemetry.addData("Measured heading", "%+.1f°", Math.toDegrees(turned));
                telemetry.update();
                nextDisplay = now + 250_000_000L;
            }
        }

        if (turned == null || !Double.isFinite(turned)) {
            return null;
        }
        reportedDegrees = Math.toDegrees(turned);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "Turn END measuredHeading=%+.2f degrees",
                reportedDegrees);
        if (turned <= 0.0) {
            return null;
        }
        return config.turnTicksToRadians.get() * (2.0 * Math.PI) / turned;
    }
}
