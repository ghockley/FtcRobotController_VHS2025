package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Current and encoder speed for every motor port on both BetaBot hubs, always on screen.
 * Every BetaBot motor is the same goBILDA 5203, so every motor encoder uses the same
 * 28 counts per motor-shaft revolution. Expansion Hub encoder ports 0-2 carry the
 * odometry pods, not motor encoders, so those show pod counts per second instead of RPM.
 */
public final class BetaBotMotorPortTelemetry {
    public static final double MOTOR_COUNTS_PER_REV = 28.0;
    private static final int PORTS_PER_HUB = 4;
    private static final int PORT_SAMPLE_INTERVAL_MS = 35;

    // Columns: command, amps, encoder speed, short name. Names go last so numbers stay aligned.
    // CH1 powers two intake motors. The third intake motor encoder is wired to CH encoder 3.
    // EH0-2 encoders are the odometry pods (left, right, strafe), shown in counts/s.
    // Encoder cables moved Nov 25: CH0 reads the BL wheel, CH1 the BR wheel, CH3 the FR wheel.
    // Motor power is unchanged: CH0 still drives the intake and CH1 the two assist motors.
    private static final String[] CONTROL_HUB_NAMES = {"int|BLe", "ast|BRe", "flywheel", "FR enc"};
    private static final String[] EXPANSION_HUB_NAMES = {"FL", "FR", "BL", "BR|FLe"};
    private static final String[] CONTROL_HUB_MOTORS = {
            RobotConstants.Motor.INTAKE_BASE, RobotConstants.Motor.INTAKE_ASSISTANT, RobotConstants.Motor.FLYWHEEL, null};
    private static final String[] EXPANSION_HUB_MOTORS = {
            RobotConstants.Wheel.FRONT_LEFT, RobotConstants.Wheel.FRONT_RIGHT,
            RobotConstants.Wheel.BACK_LEFT, RobotConstants.Wheel.BACK_RIGHT};
    public static final String FLYWHEEL_KEY = "CH2";

    private final List<LynxModule> hubs;
    private final String[] keys;
    private final boolean[] podEncoder;
    private final String[] names;
    private final DcMotor[] motors;
    private final String[] commandOverrides;
    private final String[] readings;
    private final ElapsedTime sampleTimer = new ElapsedTime();
    private LynxModule.BulkData encoderSnapshot;
    private int nextPort;

    public BetaBotMotorPortTelemetry(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        hubs.sort(Comparator.comparing(LynxModule::isParent).reversed()
                .thenComparingInt(LynxModule::getModuleAddress));
        keys = new String[hubs.size() * PORTS_PER_HUB];
        podEncoder = new boolean[keys.length];
        names = new String[keys.length];
        motors = new DcMotor[keys.length];
        commandOverrides = new String[keys.length];
        readings = new String[keys.length];
        for (int i = 0; i < keys.length; i++) {
            LynxModule hub = hubs.get(i / PORTS_PER_HUB);
            int port = i % PORTS_PER_HUB;
            keys[i] = (hub.isParent() ? "CH" : "EH") + port;
            podEncoder[i] = !hub.isParent() && port <= 2;
            names[i] = hub.isParent() ? CONTROL_HUB_NAMES[port] : EXPANSION_HUB_NAMES[port];
            String motorName = hub.isParent() ? CONTROL_HUB_MOTORS[port] : EXPANSION_HUB_MOTORS[port];
            motors[i] = motorName == null ? null : hardwareMap.tryGet(DcMotor.class, motorName);
        }
        reset();
    }

    public Set<String> driverStationKeys() {
        return new HashSet<>(Arrays.asList(keys));
    }

    public void reset() {
        Arrays.fill(readings, "  ...waiting...  ");
        nextPort = 0;
        sampleTimer.reset();
    }

    public void addReadings(TelemetryMirror telemetry) {
        if (keys.length > 0 && sampleTimer.milliseconds() >= PORT_SAMPLE_INTERVAL_MS) {
            sampleNextPort();
            sampleTimer.reset();
        }
        for (int i = 0; i < keys.length; i++) {
            telemetry.addData(keys[i], commandText(i) + " " + readings[i] + " " + names[i]);
        }
    }

    /** Replaces the command column for one port, e.g. the flywheel, whose power reading is not its command. */
    public void setCommandText(String key, String text) {
        for (int i = 0; i < keys.length; i++) {
            if (keys[i].equals(key)) {
                commandOverrides[i] = text;
            }
        }
    }

    // Final applied power, after every drive input, ramp and limit: what the hub is sending the motor.
    private String commandText(int i) {
        if (commandOverrides[i] != null) {
            return commandOverrides[i];
        }
        return motors[i] == null ? "    -" : percentText(motors[i].getPower());
    }

    /** Signed motor-shaft RPM from encoder counts per second, same for every BetaBot motor. */
    public static double motorRpm(double countsPerSecond) {
        return countsPerSecond * 60.0 / MOTOR_COUNTS_PER_REV;
    }

    /** Motor power as a 5-character percent, or "  off". */
    public static String percentText(double power) {
        return power == 0 ? "  off" : String.format(Locale.ROOT, "%+4.0f%%", power * 100);
    }

    private void sampleNextPort() {
        LynxModule hub = hubs.get(nextPort / PORTS_PER_HUB);
        int port = nextPort % PORTS_PER_HUB;
        // Take one encoder snapshot per hub and stagger the separate current requests.
        if (port == 0) {
            encoderSnapshot = hub.getBulkData();
        }
        String encoder;
        if (encoderSnapshot.isFake()) {
            encoder = "   n/a   ";
        } else if (podEncoder[nextPort]) {
            encoder = String.format(Locale.ROOT, "%+6dc/s", encoderSnapshot.getMotorVelocity(port));
        } else {
            encoder = String.format(Locale.ROOT, "%+6.0frpm", motorRpm(encoderSnapshot.getMotorVelocity(port)));
        }
        readings[nextPort] = readCurrent(hub, port) + " " + encoder;
        nextPort = (nextPort + 1) % keys.length;
    }

    private String readCurrent(LynxModule hub, int port) {
        LynxGetADCCommand command = new LynxGetADCCommand(hub,
                LynxGetADCCommand.Channel.motorCurrent(port), LynxGetADCCommand.Mode.ENGINEERING);
        try {
            int milliamps = command.sendReceive().getValue();
            return String.format(Locale.ROOT, "%4.2fA", milliamps / 1000.0);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return " n/aA";
        } catch (LynxNackException e) {
            return " n/aA";
        }
    }
}
