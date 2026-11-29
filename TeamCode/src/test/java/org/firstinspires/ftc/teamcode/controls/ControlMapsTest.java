package org.firstinspires.ftc.teamcode.controls;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robot.FlywheelOptions;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;

/** The control maps: the files, the engine (Normal must be the old TeleOp exactly), and the robot's map list. */
class ControlMapsTest {
    private static final String ASSETS = "src/main/assets/controls/";

    static String read(String path) throws IOException {
        return new String(Files.readAllBytes(Paths.get(ASSETS + path)), StandardCharsets.UTF_8);
    }

    static ControlMap normal() throws IOException { return ControlMap.fromJson(read("maps/normal.json")); }
    static ControlMap solo() throws IOException { return ControlMap.fromJson(read("maps/solo.json")); }

    @Test
    void pageActionListMatchesTheCode() throws IOException {
        Set<String> page = new HashSet<>();
        for (JsonElement e : new com.google.gson.Gson().fromJson(read("actions.json"), com.google.gson.JsonArray.class)) {
            page.add(e.getAsJsonObject().get("id").getAsString());
        }
        Set<String> code = new HashSet<>();
        for (ControlAction a : ControlAction.values()) code.add(a.id);
        assertEquals(code, page);
    }

    @Test
    void builtInMapsAreCompleteAndClean() throws IOException {
        for (ControlMap m : Arrays.asList(normal(), solo())) {
            assertEquals(new ArrayList<String>(), m.errors(), m.name);
            assertEquals(new ArrayList<String>(), m.conflicts(), m.name);
            for (ControlAction a : ControlAction.values()) assertTrue(m.bind.containsKey(a.id), m.name + " " + a.id);
        }
        assertTrue(normal().usesPad(2));
        assertFalse(solo().usesPad(2));
        assertFalse(normal().flywheelOptions().anyOn());
        FlywheelOptions solo = solo().flywheelOptions();
        assertTrue(solo.isOn(FlywheelOptions.Option.REAL_RPM));
        assertTrue(solo.isOn(FlywheelOptions.Option.HOLD_CONTROL));
        assertTrue(solo.isOn(FlywheelOptions.Option.FIRE_WAITS));
        assertEquals(400, normal().settings.rampUpMs);
        assertEquals(200, normal().settings.rampDownMs);
        assertEquals(200, solo().settings.rampUpMs);
        assertEquals(167, solo().settings.rampDownMs);
    }

    @Test
    void badBindingsAreCaught() throws IOException {
        ControlMap m = normal();
        m.bind.put("drive", "1:a");
        m.bind.put("fire", "2:left_stick");
        m.bind.put("flower", "always");
        m.bind.put("aim", "3:y");
        List<String> errors = m.errors();
        assertEquals(4, errors.size(), errors.toString());
        ControlMap shared = normal();
        shared.bind.put("flywheel", "1:left_trigger");
        assertEquals(Arrays.asList("Gamepad 1 left_trigger: holdPosition, flywheel"), shared.conflicts());
    }

    // ---------------- the engine ----------------

    private static Gamepad randomPad(Random r) {
        Gamepad g = new Gamepad();
        g.left_stick_x = r.nextFloat() * 2 - 1;
        g.left_stick_y = r.nextFloat() * 2 - 1;
        g.right_stick_x = r.nextFloat() * 2 - 1;
        g.right_stick_y = r.nextFloat() * 2 - 1;
        g.left_trigger = r.nextBoolean() ? r.nextFloat() : 0f;
        g.right_trigger = r.nextBoolean() ? r.nextFloat() : 0f;
        g.a = r.nextBoolean(); g.b = r.nextBoolean(); g.x = r.nextBoolean(); g.y = r.nextBoolean();
        g.dpad_up = r.nextBoolean(); g.dpad_down = r.nextBoolean();
        g.dpad_left = r.nextBoolean(); g.dpad_right = r.nextBoolean();
        g.left_bumper = r.nextBoolean(); g.right_bumper = r.nextBoolean(); g.back = r.nextBoolean();
        g.left_stick_button = r.nextBoolean(); g.right_stick_button = r.nextBoolean();
        return g;
    }

    /** Everything the drive, capture, intake, shooter, flower and Limelight code reads from its pad. */
    private static Map<String, Object> driverReads(Gamepad g) {
        Map<String, Object> m = new HashMap<>();
        m.put("lx", g.left_stick_x); m.put("ly", g.left_stick_y); m.put("rx", g.right_stick_x);
        m.put("lt", g.left_trigger); m.put("rt", g.right_trigger); m.put("b", g.b); m.put("x", g.x);
        m.put("lb", g.left_bumper); m.put("rb", g.right_bumper); m.put("back", g.back);
        m.put("up", g.dpad_up); m.put("down", g.dpad_down); m.put("left", g.dpad_left); m.put("right", g.dpad_right);
        return m;
    }

    private static Map<String, Object> operatorReads(Gamepad g) {
        Map<String, Object> m = new HashMap<>();
        m.put("rt", g.right_trigger); m.put("rb", g.right_bumper); m.put("lt", g.left_trigger); m.put("x", g.x);
        m.put("up", g.dpad_up); m.put("down", g.dpad_down); m.put("a", g.a); m.put("y", g.y);
        return m;
    }

    @Test
    void normalIsTheOldTeleOpExactly() throws IOException {
        ControlEngine engine = new ControlEngine(normal());
        Random r = new Random(3861);
        for (int i = 0; i < 2000; i++) {
            Gamepad p1 = randomPad(r);
            Gamepad p2 = randomPad(r);
            engine.update(p1, p2);
            assertEquals(driverReads(p1), driverReads(engine.driver()), "loop " + i);
            assertEquals(operatorReads(p2), operatorReads(engine.operator()), "loop " + i);
            assertFalse(engine.idleReverse());
        }
    }

    @Test
    void soloPutsEverythingOnGamepadOne() throws IOException {
        ControlEngine e = new ControlEngine(solo());
        Gamepad p1 = new Gamepad();
        Gamepad p2 = randomPad(new Random(1));   // gamepad 2 is ignored in Solo
        p2.dpad_up = p2.dpad_left = p2.x = p2.a = false;
        p1.left_trigger = 0.8f;   // flywheel
        p1.right_trigger = 0.6f;  // intake
        p1.x = true;              // fire
        p1.a = true;              // flower
        p1.y = true;              // aim
        p1.dpad_up = true;        // flywheel faster
        p1.left_stick_x = 0.3f;
        p1.right_stick_x = -0.4f;
        e.update(p1, p2);
        Gamepad d = e.driver();
        Gamepad o = e.operator();
        assertEquals(0.8f, o.left_trigger, 1e-6);
        assertEquals(0.6f, o.right_trigger, 1e-6);
        assertTrue(o.x);
        assertTrue(o.a);
        assertTrue(o.y);
        assertTrue(o.dpad_up);
        assertFalse(o.right_bumper);
        // nothing leaks into the drive: no hold, no turn hold, no anti-slip, no ramp-down key, no speed preset
        assertEquals(0f, d.left_trigger, 1e-6);
        assertEquals(0f, d.right_trigger, 1e-6);
        assertFalse(d.b);
        assertFalse(d.x);
        assertFalse(d.dpad_up);
        assertEquals(0.3f, d.left_stick_x, 1e-6);
        assertEquals(-0.4f, d.right_stick_x, 1e-6);

        // stick clicks: hold position and turn hold
        Gamepad clicks = new Gamepad();
        clicks.left_stick_button = true;
        clicks.right_stick_button = true;
        e.update(clicks, p2);
        assertEquals(1f, e.driver().left_trigger, 1e-6);
        assertEquals(1f, e.driver().right_trigger, 1e-6);
    }

    @Test
    void soloBTogglesIdleReverse() throws IOException {
        ControlEngine e = new ControlEngine(solo());
        Gamepad b = new Gamepad();
        b.b = true;
        Gamepad none = new Gamepad();
        assertFalse(e.idleReverse());
        e.update(b, none);
        assertTrue(e.idleReverse());
        e.update(b, none);          // still held: no second toggle
        assertTrue(e.idleReverse());
        e.update(none, none);
        e.update(b, none);
        assertFalse(e.idleReverse());
    }

    @Test
    void soloSpeedStepsPressTheDrivePresets() throws IOException {
        ControlEngine e = new ControlEngine(solo());
        Gamepad slower = new Gamepad();
        slower.dpad_right = true;
        Gamepad faster = new Gamepad();
        faster.dpad_left = true;
        Gamepad none = new Gamepad();
        assertEquals(1.0, e.speed(), 1e-9);
        e.update(slower, none);                     // 100 -> 75
        assertEquals(0.75, e.speed(), 1e-9);
        assertFalse(e.driver().dpad_right);         // the preset is pressed on the next loop
        e.update(slower, none);                     // held: no second step
        assertTrue(e.driver().dpad_right);          // 75% preset, one loop
        e.update(none, none);
        assertFalse(e.driver().dpad_right);
        e.update(slower, none);                     // 75 -> 50
        e.update(none, none);
        assertTrue(e.driver().dpad_down);
        for (int i = 0; i < 5; i++) {               // can't go below 25%
            e.update(slower, none);
            e.update(none, none);
        }
        assertEquals(0.25, e.speed(), 1e-9);
        e.update(faster, none);                     // 25 -> 50
        e.update(none, none);
        assertEquals(0.50, e.speed(), 1e-9);
        assertTrue(e.driver().dpad_down);
    }

    @Test
    void alwaysHoldsAnAction() throws IOException {
        ControlMap m = solo();
        m.bind.put("antiSlip", "always");
        ControlEngine e = new ControlEngine(m);
        e.update(new Gamepad(), new Gamepad());
        assertTrue(e.driver().b);
    }

    // ---------------- the robot's map list ----------------

    private static ControlsLibrary library(Map<String, String> store, String build) throws IOException {
        ControlsLibrary.Storage storage = new ControlsLibrary.Storage() {
            @Override public String get(String key) { return store.get(key); }
            @Override public void put(String key, String value) { store.put(key, value); }
        };
        return new ControlsLibrary(new ArrayList<>(Arrays.asList(normal(), solo())), storage, build);
    }

    @Test
    void buildPicksTheStartingMapAndThePageCanChangeIt() throws IOException {
        Map<String, String> store = new HashMap<>();
        assertEquals("Normal", library(store, "normal").active().name);
        assertEquals("Solo", library(store, "solo").active().name);

        ControlsLibrary lib = library(store, "normal");
        assertNull(lib.setActive("solo"));
        assertEquals("Solo", library(store, "normal").active().name);
        // installing a build with a different starting map starts in that map
        assertEquals("Solo", library(store, "solo").active().name);
        assertNull(library(store, "solo").setActive("Normal"));
        assertEquals("Normal", library(store, "solo").active().name);
        assertEquals("Normal", library(store, "normal").active().name);
        assertNotNull(lib.setActive("nope"));
    }

    @Test
    void editedMapsAreSavedButBuiltInsAreNot() throws IOException {
        Map<String, String> store = new HashMap<>();
        ControlsLibrary lib = library(store, "normal");
        ControlMap mine = solo();
        assertNotNull(lib.save(mine));                    // "Solo" is built in
        mine.name = "Ethan";
        mine.bind.put("aim", "1:back");                   // shares back with capture: allowed, page warns
        assertNull(lib.save(mine));
        assertEquals(3, lib.all().size());
        assertEquals("1:back", lib.find("ethan").binding(ControlAction.AIM));
        assertNull(lib.setActive("Ethan"));
        assertEquals("Ethan", library(store, "normal").active().name);
        assertNull(lib.delete("Ethan"));
        assertEquals("Normal", library(store, "normal").active().name);
        assertNotNull(lib.delete("Normal"));
        ControlMap broken = normal();
        broken.name = "Broken";
        broken.bind.put("drive", "none");
        assertNotNull(lib.save(broken));
        assertTrue(lib.stateJson("BETABOT", "abc1234", "[]").contains("\"active\":\"Normal\""));
    }
}
