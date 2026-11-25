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

/** Passive measurements for every motor and encoder port, including unnamed ports. */
public final class BetaBotMotorPortTelemetry {
    public static final String SCREEN_HINT = "Motor ports";
    private static final int PORTS_PER_HUB = 4;
    private static final int PORT_SAMPLE_INTERVAL_MS = 35;

    private final List<LynxModule> hubs;
    private final String[] keys;
    private final String[] readings;
    private final ElapsedTime sampleTimer = new ElapsedTime();
    private LynxModule.BulkData encoderSnapshot;
    private int nextPort;

    public BetaBotMotorPortTelemetry(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        hubs.sort(Comparator.comparing(LynxModule::isParent).reversed()
                .thenComparingInt(LynxModule::getModuleAddress));
        keys = new String[hubs.size() * PORTS_PER_HUB];
        readings = new String[keys.length];
        for (int i = 0; i < keys.length; i++) {
            LynxModule hub = hubs.get(i / PORTS_PER_HUB);
            int port = i % PORTS_PER_HUB;
            String hubLabel = hub.isParent() ? "CH" : "EH" + hub.getModuleAddress();
            keys[i] = hubLabel + " M/E" + port;
        }
    }

    public Set<String> driverStationKeys() {
        Set<String> visible = new HashSet<>(Arrays.asList(keys));
        visible.add(SCREEN_HINT);
        return visible;
    }

    public void reset() {
        Arrays.fill(readings, "Waiting for sample");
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
        telemetry.addData(SCREEN_HINT, hubs.isEmpty() ? "No REV hubs found" : "G2 Back to return");
    }

    private void sampleNextPort() {
        LynxModule hub = hubs.get(nextPort / PORTS_PER_HUB);
        int port = nextPort % PORTS_PER_HUB;
        // Take one encoder snapshot per hub and stagger the separate current requests.
        if (port == 0) {
            encoderSnapshot = hub.getBulkData();
        }
        String encoder = encoderSnapshot.isFake() ? "Enc n/a" : String.format(Locale.ROOT,
                "%+d t/s", encoderSnapshot.getMotorVelocity(port));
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
