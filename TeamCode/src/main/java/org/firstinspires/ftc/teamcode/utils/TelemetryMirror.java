package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Set;

/**
 * Class that can mirror telemetry data between panels and FTC.
 * Why not use JoinedTelemetry? To avoid hard dependencies on panels throughout our code.
 * This allows us to disable panels entirely if we want. Or in the future, change to a different
 * dashboard entirely.
 */
public class TelemetryMirror {
    private TelemetryManager panelsTelemetry = null;
    private Telemetry ftcTelemetry =  null;
    private Set<String> driverStationKeys;

    private boolean usePanels() {
        return panelsTelemetry != null;
    }

    public TelemetryMirror(Telemetry telemetry, boolean usePanels) {
        if (usePanels) {
            panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        }
        setTelemetry(telemetry);
    }

    public void setTelemetry(Telemetry telemetry) {
        ftcTelemetry = telemetry;
    }

    public void setDriverStationKeys(Set<String> keys) {
        driverStationKeys = keys;
    }

    private int driverStationKeyWidth = 0;

    /** Pads Driver Station keys to one width so values line up in MONOSPACE display. */
    public void setDriverStationKeyWidth(int width) {
        driverStationKeyWidth = width;
    }

    private String driverStationKey(String key) {
        StringBuilder padded = new StringBuilder(key);
        while (padded.length() < driverStationKeyWidth) {
            padded.append(' ');
        }
        return padded.toString();
    }

    private boolean showOnDriverStation(String key) {
        return driverStationKeys == null || driverStationKeys.contains(key);
    }

    public void addData(String key, String value) {
        addData(key, value, value);
    }

    public void addData(String key, String value, String driverStationValue) {
        if (showOnDriverStation(key)) {
            ftcTelemetry.addData(driverStationKey(key), driverStationValue);
        }

        if (usePanels()) {
            panelsTelemetry.addData(key, value);
        }
    }

    public void addData(String key, Object value) {
        if (showOnDriverStation(key)) {
            ftcTelemetry.addData(driverStationKey(key), value);
        }

        if (usePanels()) {
            panelsTelemetry.addData(key, value);
        }
    }

    public void addLine(String line) {
        ftcTelemetry.addLine(line);

        if (usePanels()) {
            panelsTelemetry.addLine(line);
        }
    }

    public void update() {
        ftcTelemetry.update();

        if (usePanels()) {
            panelsTelemetry.update();
        }
    }
}
