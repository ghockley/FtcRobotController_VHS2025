package org.firstinspires.ftc.teamcode.robot;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

/**
 * INIT screen for the flywheel options: gamepad 1 D-pad up/down picks a line, A turns it on or off.
 * Each robot remembers its own choices on the robot (they start OFF = the original Shooter).
 */
public class FlywheelOptionsScreen {
    private static final String PREFS = "team3861-flywheel-options";

    private final FlywheelOptions options = new FlywheelOptions();
    private final SharedPreferences prefs;
    private final String robot;
    private final DButton up = new DButton();
    private final DButton down = new DButton();
    private final DButton toggle = new DButton();
    private int cursor;

    public FlywheelOptionsScreen(Context context, RobotBase.RobotId robotId) {
        this.robot = String.valueOf(robotId);
        this.prefs = context == null ? null : context.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        for (FlywheelOptions.Option option : FlywheelOptions.Option.values()) {
            options.set(option, prefs != null && prefs.getBoolean(key(option), false));
        }
    }

    public FlywheelOptions options() {
        return options;
    }

    private String key(FlywheelOptions.Option option) {
        return robot + "." + option.name();
    }

    /** Call every INIT loop: reads gamepad 1, saves changes, shows the list. */
    public void update(Gamepad gamepad, TelemetryMirror telemetry) {
        FlywheelOptions.Option[] all = FlywheelOptions.Option.values();
        up.update(gamepad.dpad_up);
        down.update(gamepad.dpad_down);
        toggle.update(gamepad.a);
        if (up.pressed()) cursor = (cursor + all.length - 1) % all.length;
        if (down.pressed()) cursor = (cursor + 1) % all.length;
        if (toggle.pressed()) {
            FlywheelOptions.Option option = all[cursor];
            options.toggle(option);
            if (prefs != null) prefs.edit().putBoolean(key(option), options.isOn(option)).apply();
        }
        telemetry.addData("Flywheel options", robot + " (gamepad 1: D-pad picks, A on/off)");
        for (int i = 0; i < all.length; i++) {
            telemetry.addData((i == cursor ? "> " : "  ") + (i + 1),
                    (options.isOn(all[i]) ? "ON   " : "off  ") + all[i].label);
        }
    }

    /** One line for the driving screen, e.g. "RPM, hold, fire waits" or "original". */
    public static String summary(FlywheelOptions options) {
        StringBuilder text = new StringBuilder();
        if (options.isOn(FlywheelOptions.Option.REAL_RPM)) text.append("real RPM");
        if (options.isOn(FlywheelOptions.Option.HOLD_CONTROL)) text.append(text.length() > 0 ? ", " : "").append("hold");
        if (options.isOn(FlywheelOptions.Option.FIRE_WAITS)) text.append(text.length() > 0 ? ", " : "").append("fire waits");
        return text.length() > 0 ? text.toString() : "original";
    }
}
