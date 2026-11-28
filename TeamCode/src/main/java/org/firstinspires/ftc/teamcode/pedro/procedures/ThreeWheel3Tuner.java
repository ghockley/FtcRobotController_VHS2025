package org.firstinspires.ftc.teamcode.pedro.procedures;

import android.content.Context;
import android.content.SharedPreferences;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Three Wheel Tuner, 3 steps (user, Nov 27 2026): Setup every time, then
 *   Forward: pick which way "out" is, Start, move the distance, click Out, move back to the mark, click Back.
 *   Strafe:  the same sideways, with live x/y/heading from the forward calibration.
 *   Turn:    N counterclockwise turns, one Stop.
 * Pedro's own tuner measured every pod separately and never used one measurement to check another; this one
 * chains them (see ThreeWheel3Math). Every step logs its pod counts (ThreeWheelLog) and shows live numbers
 * (ThreeWheelLive). Saved sets are separate from the original tuner's.
 */
public final class ThreeWheel3Tuner extends Procedure {
    static final String PREFIX = "team3861-tw3:";
    static final Gson JSON = new Gson();

    /** One measurement set. Raw counts are stored, so every number can be recalculated later. */
    static final class Set3 {
        String profile, build;
        String leftName, rightName, strafeName;
        double distance = 48, turns = 3, tapeLeftY, tapeRightY, tapeStrafeX;
        long createdAt = System.currentTimeMillis(), updatedAt = createdAt;
        long[] forwardOut, forwardBack, strafeOut, strafeBack, turnCounts;
        int forwardSign = 1, strafeSign = 1;
        double turnsDone;

        boolean sameSetup(Set3 o) {
            return o != null && leftName.equals(o.leftName) && rightName.equals(o.rightName) && strafeName.equals(o.strafeName)
                    && distance == o.distance && turns == o.turns && tapeLeftY == o.tapeLeftY
                    && tapeRightY == o.tapeRightY && tapeStrafeX == o.tapeStrafeX;
        }

        ThreeWheel3Math.Push forward() {
            return forwardOut == null ? null : ThreeWheel3Math.forward(new ThreeWheel3Math.Legs(forwardOut, forwardBack), distance, forwardSign);
        }

        ThreeWheel3Math.Push strafe() {
            return strafeOut == null ? null : ThreeWheel3Math.strafe(new ThreeWheel3Math.Legs(strafeOut, strafeBack), distance, strafeSign, forward());
        }

        ThreeWheel3Math.Turn turn() {
            ThreeWheel3Math.Push f = forward(), s = strafe();
            return turnCounts == null || f == null || s == null ? null
                    : ThreeWheel3Math.turn(turnCounts, turnsDone, f, s, tapeLeftY, tapeRightY, tapeStrafeX);
        }
    }

    private SharedPreferences prefs;
    private String profile;
    private List<Set3> sets;
    private Set3 set;

    public ThreeWheel3Tuner() {
        super("Three Wheel Tuner (3 steps)", "Forward out and back, strafe out and back, 3 turns. Each step checks the others.");
    }

    @Override
    public void run() throws InterruptedException {
        ThreeWheelLive.start();
        synchronized (ThreeWheel3Tuner.class) {
            try {
                prefs = AppUtil.getDefContext().getSharedPreferences("team3861-three-wheel-3", Context.MODE_PRIVATE);
                profile = ThreeWheelStore.activeProfile();
                sets = new ArrayList<>(Arrays.asList(JSON.fromJson(prefs.getString(profile, "[]"), Set3[].class)));
                set = sets.isEmpty() ? null : sets.get(0);
                setup();
                steps();
            } catch (IOException e) {
                abort("Could not save on the Control Hub: " + e.getMessage());
            } finally {
                ThreeWheelLive.idle();
            }
        }
    }

    private void save() throws IOException {
        set.updatedAt = System.currentTimeMillis();
        while (sets.size() > 30) sets.remove(sets.size() - 1);
        if (!prefs.edit().putString(profile, JSON.toJson(sets)).commit()) throw new IOException("storage did not confirm the save");
    }

    // ---------------- Setup: always shown, filled in from the saved set or the robot's code ----------------
    private void setup() throws InterruptedException, IOException {
        Set3 d = set != null ? set : defaults();
        Inputs in = inputs("Setup", view("setup", "SETUP",
                "Check these, then continue. Pod positions are your tape measurements in inches from the robot's center "
                        + "(+Y left, +X forward). If you change anything, a new measurement set starts and the old one is kept.", null));
        Inputs.Field<String> l = in.s("Left pod encoder (motor port name)").withDefault(d.leftName);
        Inputs.Field<String> r = in.s("Right pod encoder (motor port name)").withDefault(d.rightName);
        Inputs.Field<String> s = in.s("Strafe pod encoder (motor port name)").withDefault(d.strafeName);
        Inputs.Field<Double> dist = in.d("Push distance (inches)").withDefault(d.distance);
        Inputs.Field<Double> turns = in.d("Turns for the turn step").withDefault(d.turns);
        Inputs.Field<Double> ly = in.d("Left pod Y, tape (inches, + = left of center)").withDefault(d.tapeLeftY);
        Inputs.Field<Double> ry = in.d("Right pod Y, tape (inches, - = right of center)").withDefault(d.tapeRightY);
        Inputs.Field<Double> sx = in.d("Strafe pod X, tape (inches, - = behind center)").withDefault(d.tapeStrafeX);
        awaitInputs(in);
        Set3 n = new Set3();
        n.profile = profile;
        n.build = BuildConfig.VERSION_NAME;
        n.leftName = l.get().trim(); n.rightName = r.get().trim(); n.strafeName = s.get().trim();
        n.distance = dist.get() > 0 ? dist.get() : 48;
        n.turns = turns.get() > 0 ? turns.get() : 3;
        n.tapeLeftY = ly.get(); n.tapeRightY = ry.get(); n.tapeStrafeX = sx.get();
        if (!n.sameSetup(set)) {
            sets.add(0, n);
            set = n;
            save();
            ThreeWheelLog.add("New set: %.1f in pushes, %s turns, tape pods L%+.2f R%+.2f S%+.2f in, encoders %s/%s/%s",
                    n.distance, fmt(n.turns), n.tapeLeftY, n.tapeRightY, n.tapeStrafeX, n.leftName, n.rightName, n.strafeName);
        }
    }

    private Set3 defaults() {
        ThreeWheelConfig c = Constants.LOCALIZER_CONFIG_BETA;
        Set3 d = new Set3();
        d.leftName = c.leftEncoderName.get(); d.rightName = c.rightEncoderName.get(); d.strafeName = c.strafeEncoderName.get();
        d.tapeLeftY = c.leftPodY.get(); d.tapeRightY = c.rightPodY.get(); d.tapeStrafeX = c.strafePodX.get();
        return d;
    }

    // ---------------- the step cards ----------------
    private void steps() throws InterruptedException, IOException {
        String notice = "";
        for (;;) {
            String next = set.forwardOut == null ? "FORWARD" : set.strafeOut == null ? "STRAFE" : set.turnCounts == null ? "TURN" : "RESULTS";
            Inputs menu = inputs("Three Wheel Tuner (3 steps)", view("steps", next, notice, null));
            Inputs.Field<String> action = menu.s("Action").withDefault(next);
            awaitInputs(menu);
            notice = "";
            switch (action.get()) {
                case "SETUP": setup(); break;
                case "FORWARD": push(true); break;
                case "STRAFE":
                    if (set.forwardOut == null) { notice = "Do Forward first: Strafe uses it."; break; }
                    push(false); break;
                case "TURN":
                    if (set.forwardOut == null || set.strafeOut == null) { notice = "Do Forward and Strafe first: the turn uses both."; break; }
                    turn(); break;
                case "RESULTS":
                    if (set.turn() == null) { notice = "Finish Forward, Strafe and Turn first."; break; }
                    results();
                    return;
                default: notice = "Choose a step.";
            }
        }
    }

    // ---------------- Forward / Strafe: out and back in one test ----------------
    private void push(boolean forward) throws InterruptedException, IOException {
        String step = forward ? "FORWARD" : "STRAFE";
        String notice = "";
        for (;;) {
            Inputs prep = inputs(forward ? "Forward" : "Strafe", view("prepare", step, notice, null));
            Inputs.Field<String> action = prep.s("Action").withDefault("start");
            Inputs.Field<String> dir = prep.s("Direction").withDefault("normal");
            awaitInputs(prep);
            if (!"start".equals(action.get())) return;
            int sign = "reverse".equals(dir.get()) ? -1 : 1;
            String way = forward ? (sign > 0 ? "forward" : "backward") : (sign > 0 ? "left" : "right");
            long[] out = runOpMode(new Measure(step, "out", "Move " + way + " " + fmt(set.distance) + " in, then click Out.", set));
            if (out == null || maxAbs(out) < 50) { notice = "No movement on the way out. Start again."; ThreeWheelLog.add("%s: no movement on the way out", step); continue; }
            long[] back = runOpMode(new Measure(step, "back", "Move back to the start mark, then click Back.", set));
            if (back == null || maxAbs(back) < 50) { notice = "No movement on the way back. Start again."; ThreeWheelLog.add("%s: no movement on the way back", step); continue; }
            ThreeWheel3Math.Push p = forward ? ThreeWheel3Math.forward(new ThreeWheel3Math.Legs(out, back), set.distance, sign)
                    : ThreeWheel3Math.strafe(new ThreeWheel3Math.Legs(out, back), set.distance, sign, set.forward());
            String summary = forward
                    ? String.format(Locale.ROOT, "L %.1f · R %.1f ticks/in", p.leftTicksPerInch, p.rightTicksPerInch)
                    : String.format(Locale.ROOT, "%.1f ticks/in", p.strafeTicksPerInch);
            ThreeWheelLog.add("%s measured (%s first): out L%+d R%+d S%+d, back L%+d R%+d S%+d · %s", step, way,
                    out[0], out[1], out[2], back[0], back[1], back[2], summary);
            for (String c : p.checks) ThreeWheelLog.add("  %s", c);
            JsonObject pending = new JsonObject();
            pending.addProperty("summary", summary);
            pending.add("checks", JSON.toJsonTree(p.checks));
            Inputs review = inputs("Review", view("review", step, "", pending));
            Inputs.Field<String> decision = review.s("Action").withDefault("save");
            awaitInputs(review);
            if ("restart".equals(decision.get())) { notice = ""; continue; }
            if (!"save".equals(decision.get())) return;
            if (forward) { set.forwardOut = out; set.forwardBack = back; set.forwardSign = sign; set.turnCounts = null; }
            else { set.strafeOut = out; set.strafeBack = back; set.strafeSign = sign; set.turnCounts = null; }
            save();
            ThreeWheelLog.add("%s saved: %s", step, summary);
            return;
        }
    }

    // ---------------- Turn: N counterclockwise turns ----------------
    private void turn() throws InterruptedException, IOException {
        String notice = "";
        for (;;) {
            Inputs prep = inputs("Turn", view("prepare", "TURN", notice, null));
            Inputs.Field<String> action = prep.s("Action").withDefault("start");
            awaitInputs(prep);
            if (!"start".equals(action.get())) return;
            long[] counts = runOpMode(new Measure("TURN", "turn",
                    "Turn " + fmt(set.turns) + " full turns counterclockwise, stop on the mark, then click Stop.", set));
            if (counts == null || maxAbs(counts) < 200) { notice = "No turn was captured. Start again."; ThreeWheelLog.add("TURN: no turn captured"); continue; }
            ThreeWheel3Math.Turn t = ThreeWheel3Math.turn(counts, set.turns, set.forward(), set.strafe(), set.tapeLeftY, set.tapeRightY, set.tapeStrafeX);
            String summary = String.format(Locale.ROOT, "spacing %.2f in · L %+.2f R %+.2f in", t.spacingSpin, t.leftPodY, t.rightPodY);
            ThreeWheelLog.add("TURN measured: L%+d R%+d S%+d over %s turns · %s", counts[0], counts[1], counts[2], fmt(set.turns), summary);
            for (String c : t.checks) ThreeWheelLog.add("  %s", c);
            JsonObject pending = new JsonObject();
            pending.addProperty("summary", summary);
            pending.add("checks", JSON.toJsonTree(t.checks));
            Inputs review = inputs("Review", view("review", "TURN", "", pending));
            Inputs.Field<String> decision = review.s("Action").withDefault("save");
            awaitInputs(review);
            if ("restart".equals(decision.get())) continue;
            if (!"save".equals(decision.get())) return;
            set.turnCounts = counts;
            set.turnsDone = set.turns;
            save();
            ThreeWheelLog.add("TURN saved: %s", summary);
            return;
        }
    }

    // ---------------- Results: Pedro's numbers ----------------
    private void results() {
        ThreeWheel3Math.Push f = set.forward(), s = set.strafe();
        ThreeWheel3Math.Turn t = set.turn();
        double forward = (1.0 / f.leftTicksPerInch + 1.0 / f.rightTicksPerInch) / 2.0;
        double lateral = 1.0 / s.strafeTicksPerInch;
        String dl = enc(f.leftDirection), dr = enc(f.rightDirection), ds = enc(s.strafeDirection);
        result("leftPodY", t.leftPodY);
        result("rightPodY", t.rightPodY);
        result("strafePodX", t.strafePodX);
        result("forwardTicksToInches", forward);
        result("strafeTicksToInches", lateral);
        result("turnTicksToRadians", forward);
        result("leftEncoderDirection", dl);
        result("rightEncoderDirection", dr);
        result("strafeEncoderDirection", ds);
        result("podSpacingFromSpin", t.spacingSpin);
        result("podSpacingFromTape", set.tapeLeftY - set.tapeRightY);
        result("strafePodXFromSpin", t.strafePodXSpin);
        String when = new java.text.SimpleDateFormat("yyyy-MM-dd h:mm a", Locale.US).format(new java.util.Date());
        String stock =
                "// Pedro Pathing three-wheel localizer, measured " + when + " on profile " + profile + "\n" +
                "// (stock Pedro Pathing 2.x Constants.java; field names can differ slightly between Pedro versions)\n" +
                "public static ThreeWheelConstants localizerConstants = new ThreeWheelConstants()\n" +
                "        .forwardTicksToInches(" + forward + ")\n" +
                "        .strafeTicksToInches(" + lateral + ")\n" +
                "        .turnTicksToInches(" + forward + ")\n" +
                "        .leftPodY(" + r4(t.leftPodY) + ")\n" +
                "        .rightPodY(" + r4(t.rightPodY) + ")\n" +
                "        .strafePodX(" + r4(t.strafePodX) + ")\n" +
                "        .leftEncoder_HardwareMapName(\"" + set.leftName + "\")\n" +
                "        .rightEncoder_HardwareMapName(\"" + set.rightName + "\")\n" +
                "        .strafeEncoder_HardwareMapName(\"" + set.strafeName + "\")\n" +
                "        .leftEncoderDirection(" + dl + ")\n" +
                "        .rightEncoderDirection(" + dr + ")\n" +
                "        .strafeEncoderDirection(" + ds + ");";
        String team =
                "// This team's Pedro (revhub ThreeWheelConfig), inside new ThreeWheelConfig(c -> { ... })\n" +
                "c.leftEncoderName.set(\"" + set.leftName + "\");\n" +
                "c.rightEncoderName.set(\"" + set.rightName + "\");\n" +
                "c.strafeEncoderName.set(\"" + set.strafeName + "\");\n" +
                "c.leftPodY.set(" + r4(t.leftPodY) + ");\n" +
                "c.rightPodY.set(" + r4(t.rightPodY) + ");\n" +
                "c.strafePodX.set(" + r4(t.strafePodX) + ");\n" +
                "c.forwardTicksToInches.set(" + forward + ");\n" +
                "c.strafeTicksToInches.set(" + lateral + ");\n" +
                "c.turnTicksToRadians.set(" + forward + ");\n" +
                "c.leftEncoderDirection.set(" + dl + ");\n" +
                "c.rightEncoderDirection.set(" + dr + ");\n" +
                "c.strafeEncoderDirection.set(" + ds + ");";
        JsonObject values = new JsonObject();
        values.addProperty("measured", when);
        values.addProperty("profile", profile);
        values.addProperty("leftEncoder", set.leftName);
        values.addProperty("rightEncoder", set.rightName);
        values.addProperty("strafeEncoder", set.strafeName);
        values.addProperty("leftEncoderDirection", dl.replace("Encoder.", ""));
        values.addProperty("rightEncoderDirection", dr.replace("Encoder.", ""));
        values.addProperty("strafeEncoderDirection", ds.replace("Encoder.", ""));
        values.addProperty("forwardTicksToInches", forward);
        values.addProperty("strafeTicksToInches", lateral);
        values.addProperty("turnTicksToInches_or_Radians", forward);
        values.addProperty("leftPodY_inches_plusIsLeft", Double.parseDouble(r4(t.leftPodY)));
        values.addProperty("rightPodY_inches_plusIsLeft", Double.parseDouble(r4(t.rightPodY)));
        values.addProperty("strafePodX_inches_plusIsForward", Double.parseDouble(r4(t.strafePodX)));
        String json = new com.google.gson.GsonBuilder().setPrettyPrinting().create().toJson(values);
        code(Language.JAVA, stock);
        code(Language.JSON, json);
        StringBuilder text = new StringBuilder();
        text.append("Pedro Pathing three-wheel localizer numbers\nMeasured ").append(when).append(", profile ").append(profile)
                .append(", Three Wheel Tuner (3 steps), build ").append(BuildConfig.VERSION_NAME).append("\n\n");
        text.append("Encoders: left ").append(set.leftName).append(" (").append(dl).append("), right ").append(set.rightName)
                .append(" (").append(dr).append("), strafe ").append(set.strafeName).append(" (").append(ds).append(")\n");
        text.append(String.format(Locale.ROOT, "forwardTicksToInches %s (%.2f ticks per inch)%n", forward, 1 / forward));
        text.append(String.format(Locale.ROOT, "strafeTicksToInches  %s (%.2f ticks per inch)%n", lateral, 1 / lateral));
        text.append("turnTicksToInches / turnTicksToRadians = forwardTicksToInches\n");
        text.append(String.format(Locale.ROOT, "leftPodY  %+.4f in (+ = left of robot center)%nrightPodY %+.4f in%nstrafePodX %+.4f in (+ = forward of robot center)%n%n",
                t.leftPodY, t.rightPodY, t.strafePodX));
        text.append("Checks:\n");
        for (String c : f.checks) text.append("  Forward: ").append(c).append("\n");
        for (String c : s.checks) text.append("  Strafe: ").append(c).append("\n");
        for (String c : t.checks) text.append("  Turn: ").append(c).append("\n");
        text.append("\n").append(stock).append("\n\n").append(team).append("\n\nJSON:\n").append(json).append("\n");
        ThreeWheelLive.saveResults(text.toString());
        ThreeWheelLog.add("RESULTS: leftPodY %+.3f rightPodY %+.3f strafePodX %+.3f forward %.10f strafe %.10f turn %.10f dirs %s/%s/%s",
                t.leftPodY, t.rightPodY, t.strafePodX, forward, lateral, forward, dl, dr, ds);
    }

    // ---------------- page data ----------------
    private String view(String phase, String step, String instruction, JsonObject pending) {
        JsonObject v = new JsonObject();
        v.addProperty("phase", phase);
        v.addProperty("step", step);
        v.addProperty("instruction", instruction);
        v.addProperty("livePort", ThreeWheelLive.PORT);
        if (set != null) {
            JsonObject s = new JsonObject();
            s.addProperty("distance", set.distance);
            s.addProperty("turns", set.turns);
            s.addProperty("tapeLeftY", set.tapeLeftY);
            s.addProperty("tapeRightY", set.tapeRightY);
            s.addProperty("tapeStrafeX", set.tapeStrafeX);
            s.addProperty("createdAt", set.createdAt);
            ThreeWheel3Math.Push f = set.forward(), st = set.strafe();
            ThreeWheel3Math.Turn t = set.turn();
            if (f != null) s.addProperty("FORWARD", String.format(Locale.ROOT, "L %.1f · R %.1f ticks/in", f.leftTicksPerInch, f.rightTicksPerInch));
            if (st != null) s.addProperty("STRAFE", String.format(Locale.ROOT, "%.1f ticks/in", st.strafeTicksPerInch));
            if (t != null) s.addProperty("TURN", String.format(Locale.ROOT, "spacing %.2f in", t.spacingSpin));
            v.add("set", s);
        }
        if (pending != null) v.add("pending", pending);
        v.add("log", JSON.toJsonTree(ThreeWheelLog.recent()));
        return PREFIX + v;
    }

    static String fmt(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.format(Locale.ROOT, "%.2f", v);
    }

    private static String enc(double d) { return d < 0 ? "Encoder.REVERSE" : "Encoder.FORWARD"; }

    private static String r4(double v) { return String.format(Locale.ROOT, "%.4f", v); }

    private static long maxAbs(long[] a) { return Math.max(Math.abs(a[0]), Math.max(Math.abs(a[1]), Math.abs(a[2]))); }

    // ---------------- the measurement: reads the three pods directly ----------------
    static final class Measure extends TuningOpMode<long[]> {
        private final String step, leg;
        private final Set3 set;

        Measure(String step, String leg, String instruction, Set3 set) {
            super(title(step, leg), instruction, true);
            this.step = step;
            this.leg = leg;
            this.set = set;
        }

        static String title(String step, String leg) {
            String s = step.equals("FORWARD") ? "Forward" : step.equals("STRAFE") ? "Strafe" : "Turn";
            return leg.equals("turn") ? s : s + ": " + (leg.equals("out") ? "out" : "back to start");
        }

        @Override
        protected long[] runTuningOpMode() {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            DcMotorEx[] pods = {hardwareMap.get(DcMotorEx.class, set.leftName), hardwareMap.get(DcMotorEx.class, set.rightName),
                    hardwareMap.get(DcMotorEx.class, set.strafeName)};
            ThreeWheel3Math.Push f = set.forward(), s = set.strafe();
            waitForStart();
            long[] start = read(pods);
            long[] last = start.clone();
            ThreeWheelLog.add("%s START · pod counts L%d R%d S%d", title(step, leg), start[0], start[1], start[2]);
            long nextLive = 0, nextLog = System.nanoTime() + 1_000_000_000L;
            while (!isStopRequested()) {
                long[] now = read(pods);
                // A read that races with Stop can come back as zero: never use one taken after Stop,
                // and ignore a jump no hand push can make in one loop (more than ~4 in in a few ms).
                if (isStopRequested()) break;
                if (Math.abs(now[0] - last[0]) > 2000 || Math.abs(now[1] - last[1]) > 2000 || Math.abs(now[2] - last[2]) > 2000) {
                    ThreeWheelLog.add("%s: ignored a jump in one read (L%d R%d S%d -> L%d R%d S%d)", title(step, leg),
                            last[0], last[1], last[2], now[0], now[1], now[2]);
                    continue;
                }
                last = now;
                long t = System.nanoTime();
                if (t - nextLive >= 0) {
                    ThreeWheelLive.publish(live(delta(last, start), f, s));
                    nextLive = t + 100_000_000L;
                }
                if (t - nextLog >= 0) {
                    long[] d = delta(last, start);
                    ThreeWheelLog.add("%s SAMPLE · pod travel L%+d R%+d S%+d", title(step, leg), d[0], d[1], d[2]);
                    nextLog = t + 1_000_000_000L;
                }
            }
            long[] d = delta(last, start);
            ThreeWheelLog.add("%s END · last live pod travel L%+d R%+d S%+d", title(step, leg), d[0], d[1], d[2]);
            ThreeWheelLive.idle();
            return d;
        }

        private String live(long[] d, ThreeWheel3Math.Push f, ThreeWheel3Math.Push s) {
            JsonObject o = new JsonObject();
            o.addProperty("active", true);
            o.addProperty("title", title(step, leg));
            o.addProperty("leg", leg);
            o.add("counts", JSON.toJsonTree(d));
            if (f != null) {
                double inL = d[0] * f.leftDirection / f.leftTicksPerInch, inR = d[1] * f.rightDirection / f.rightTicksPerInch;
                double spacing = set.tapeLeftY - set.tapeRightY;
                double heading = (inR - inL) / spacing;
                double sTpi = s != null ? s.strafeTicksPerInch : (f.leftTicksPerInch + f.rightTicksPerInch) / 2;
                double sDir = s != null ? s.strafeDirection : 1;
                double inS = d[2] * sDir / sTpi;
                o.addProperty("x", (inL + inR) / 2);
                o.addProperty("y", inS - set.tapeStrafeX * heading);
                o.addProperty("heading", Math.toDegrees(heading));
                o.addProperty("strafeCalibrated", s != null);
            }
            o.addProperty("t", System.currentTimeMillis());
            return o.toString();
        }

        private static long[] read(DcMotorEx[] pods) {
            long[] out = new long[3];
            for (int i = 0; i < 3; i++) {
                long p = pods[i].getCurrentPosition();
                out[i] = pods[i].getDirection() == DcMotorSimple.Direction.REVERSE ? -p : p;
            }
            return out;
        }

        private static long[] delta(long[] a, long[] b) { return new long[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    }
}
