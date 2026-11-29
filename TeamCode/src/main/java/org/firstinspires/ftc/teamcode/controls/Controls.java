package org.firstinspires.ftc.teamcode.controls;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.teamcode.BuildConfig;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * The robot side of the control maps: built-in maps from the app's assets, edited ones in this Control Hub's
 * SharedPreferences ("team3861-controls"), and the Controls page server, started when the robot app starts.
 */
public final class Controls {
    public static final String TAG = "Controls";
    static final String PREFS = "team3861-controls";
    static final String ASSET_DIR = "controls";
    private static Context appContext;
    private static long lastLive;

    private Controls() {}

    /** Runs once when the robot app starts: the Controls page is up whenever the app is. */
    @OnCreate
    public static void onCreate(Context context) {
        try {
            start(context);
        } catch (Throwable t) {
            RobotLog.ww(TAG, "Controls page not started: %s", t.toString());
        }
    }

    /** Safe to call again (TeleOp calls it too, in case the start hook didn't run). */
    public static synchronized void start(Context context) {
        if (context != null && appContext == null) appContext = context.getApplicationContext();
        ControlsServer.start();
    }

    /** The build's starting map: gradlew -Pcontrols=solo (default normal). */
    public static String buildDefault() {
        return BuildConfig.CONTROLS;
    }

    public static synchronized ControlsLibrary library(Context context) {
        if (context != null && appContext == null) appContext = context.getApplicationContext();
        Context c = appContext;
        if (c == null) throw new IllegalStateException("no app context yet");
        final SharedPreferences prefs = c.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        ControlsLibrary.Storage storage = new ControlsLibrary.Storage() {
            @Override public String get(String key) { return prefs.getString(key, null); }
            @Override public void put(String key, String value) { prefs.edit().putString(key, value).commit(); }
        };
        return new ControlsLibrary(builtIns(c), storage, buildDefault());
    }

    static List<ControlMap> builtIns(Context c) {
        List<ControlMap> maps = new ArrayList<>();
        // Normal first, then the rest by file name.
        for (String file : new String[]{"normal.json", "solo.json"}) {
            ControlMap m = load(c, ASSET_DIR + "/maps/" + file);
            if (m != null) maps.add(m);
        }
        try {
            String[] files = c.getAssets().list(ASSET_DIR + "/maps");
            if (files != null) {
                java.util.Arrays.sort(files);
                for (String file : files) {
                    if (!file.endsWith(".json") || file.equals("normal.json") || file.equals("solo.json")) continue;
                    ControlMap m = load(c, ASSET_DIR + "/maps/" + file);
                    if (m != null) maps.add(m);
                }
            }
        } catch (IOException e) {
            RobotLog.ww(TAG, "map list: %s", e.toString());
        }
        if (maps.isEmpty()) throw new IllegalStateException("no built-in control maps in the app");
        return maps;
    }

    private static ControlMap load(Context c, String path) {
        try {
            return ControlMap.fromJson(asset(c, path));
        } catch (Exception e) {
            RobotLog.ww(TAG, "built-in map %s not loaded: %s", path, e.toString());
            return null;
        }
    }

    static String asset(Context c, String path) throws IOException {
        try (InputStream in = c.getAssets().open(path)) {
            return new String(readAll(in), StandardCharsets.UTF_8);
        }
    }

    static byte[] readAll(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buf = new byte[8192];
        int n;
        while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
        return out.toByteArray();
    }

    static Context context() {
        return appContext;
    }

    /** OpModes call this every loop (it's cheap): the page's live view shows these two gamepads. */
    public static void publishLive(com.qualcomm.robotcore.hardware.Gamepad pad1,
                                   com.qualcomm.robotcore.hardware.Gamepad pad2, String opMode) {
        long now = System.currentTimeMillis();
        if (now - lastLive < 80) return;   // about 12 times a second is plenty for the page
        lastLive = now;
        // A System property, like the tuner's live feed: the page server and the OpModes may be loaded twice.
        System.setProperty("team3861.controls.live", ControlEngine.liveJson(pad1, pad2, opMode));
    }
}
