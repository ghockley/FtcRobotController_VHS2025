package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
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

    private static final String[] CONTROL_HUB_LABELS = {
            "CH0 intake", "CH1 assist (2 motors)", "CH2 flywheel", "CH3 (empty)"};
    private static final String[] EXPANSION_HUB_LABELS = {
            "EH0 frontLeft / left pod", "EH1 frontRight / right pod",
            "EH2 backLeft / strafe pod", "EH3 backRight"};

    private final List<LynxModule> hubs;
    private final String[] keys;
    private final boolean[] podEncoder;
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
        readings = new String[keys.length];
        for (int i = 0; i < keys.length; i++) {
            LynxModule hub = hubs.get(i / PORTS_PER_HUB);
            int port = i % PORTS_PER_HUB;
            keys[i] = hub.isParent() ? CONTROL_HUB_LABELS[port] : EXPANSION_HUB_LABELS[port];
            podEncoder[i] = !hub.isParent() && port <= 2;
        }
        reset();
    }

    public Set<String> driverStationKeys() {
        return new HashSet<>(Arrays.asList(keys));
    }

    public void reset() {
        Arrays.fill(readings, "waiting");
        nextPort = 0;
        sampleTimer.reset();
    }

    public void addReadings(TelemetryMirror telemetry) {
        if (keys.length > 0 && sampleTimer.milliseconds() >= PORT_SAMPLE_INTERVAL_MS) {
            sampleNextPort();
            sampleTimer.reset();
        }
        for (int i = 0; i < keys.length; i++) {
            telemetry.addData(keys[i], readings[i]);
        }
    }

    /** Signed motor-shaft RPM from encoder counts per second, same for every BetaBot motor. */
    public static double motorRpm(double countsPerSecond) {
        return countsPerSecond * 60.0 / MOTOR_COUNTS_PER_REV;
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
            encoder = "enc n/a";
        } else if (podEncoder[nextPort]) {
            encoder = String.format(Locale.ROOT, "pod %+d counts/s", encoderSnapshot.getMotorVelocity(port));
        } else {
            encoder = String.format(Locale.ROOT, "%+.0f RPM", motorRpm(encoderSnapshot.getMotorVelocity(port)));
        }
        readings[nextPort] = readCurrent(hub, port) + " | " + encoder;
        nextPort = (nextPort + 1) % keys.length;
    }

    private String readCurrent(LynxModule hub, int port) {
        LynxGetADCCommand command = new LynxGetADCCommand(hub,
                LynxGetADCCommand.Channel.motorCurrent(port), LynxGetADCCommand.Mode.ENGINEERING);
        try {
            int milliamps = command.sendReceive().getValue();
            return String.format(Locale.ROOT, "%.2f A", milliamps / 1000.0);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return "A n/a";
        } catch (LynxNackException e) {
            return "A n/a";
        }
    }
}
