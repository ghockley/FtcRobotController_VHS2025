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
        // Refine (user, Nov 27): wheel sizes for the spec check, and the loop recordings (raw counts from the start mark)
        double podWheelMm = 32, countsPerRev = 2000, driveWheelMm = 104, scaleDistance = 96, loopRounds = 2;
        List<List<long[]>> loop1 = new ArrayList<>(), loop3 = new ArrayList<>();
        List<long[]> scaleLegs;

        double specTicksPerInch() { return countsPerRev / (Math.PI * podWheelMm / 25.4); }
        double turnsDone;

        boolean sameSetup(Set3 o) {
            return o != null && leftName.equals(o.leftName) && rightName.equals(o.rightName) && strafeName.equals(o.strafeName)
                    && near(distance, o.distance) && near(turns, o.turns) && near(tapeLeftY, o.tapeLeftY)
                    && near(tapeRightY, o.tapeRightY) && near(tapeStrafeX, o.tapeStrafeX);
        }

        // the page shows 4 decimals; a difference under a thousandth of an inch isn't a new setup
        private static boolean near(double a, double b) {
            return Math.abs(a - b) < 1e-3;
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
        Inputs.Field<Double> podMm = in.d("Pod wheel diameter (mm)").withDefault(d.podWheelMm);
        Inputs.Field<Double> cpr = in.d("Encoder counts per turn").withDefault(d.countsPerRev);
        Inputs.Field<Double> driveMm = in.d("Drive wheel diameter (mm)").withDefault(d.driveWheelMm);
        Inputs.Field<Double> scaleD = in.d("Scale marks distance (inches)").withDefault(d.scaleDistance);
        Inputs.Field<Double> rounds = in.d("Loop 1 rounds").withDefault(d.loopRounds);
        awaitInputs(in);
        Set3 n = new Set3();
        n.profile = profile;
        n.build = BuildConfig.VERSION_NAME;
        n.leftName = l.get().trim(); n.rightName = r.get().trim(); n.strafeName = s.get().trim();
        n.distance = dist.get() > 0 ? dist.get() : 48;
        n.turns = turns.get() > 0 ? turns.get() : 3;
        n.tapeLeftY = ly.get(); n.tapeRightY = ry.get(); n.tapeStrafeX = sx.get();
        n.podWheelMm = podMm.get() > 0 ? podMm.get() : 32;
        n.countsPerRev = cpr.get() > 0 ? cpr.get() : 2000;
        n.driveWheelMm = driveMm.get() > 0 ? driveMm.get() : 104;
        n.scaleDistance = scaleD.get() > 0 ? scaleD.get() : 96;
        n.loopRounds = rounds.get() > 0 ? rounds.get() : 2;
        if (n.sameSetup(set)) {   // keep the set; the wheel sizes, mark distance and rounds just update it
            set.podWheelMm = n.podWheelMm; set.countsPerRev = n.countsPerRev; set.driveWheelMm = n.driveWheelMm;
            set.scaleDistance = n.scaleDistance; set.loopRounds = n.loopRounds;
            save();
        } else {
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
                case "LOOP1": loop("LOOP1"); break;
                case "LOOP3": loop("LOOP3"); break;
                case "SCALE": scale(); break;
                case "REFINED":
                    if (set.loop1.isEmpty() && set.loop3.isEmpty() && set.scaleLegs == null) { notice = "Do at least one Refine loop or the Scale first."; break; }
                    refined();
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

    // ---------------- Refine: closed loops from the start mark, and the fixed-leg Scale ----------------
    /** The robot's current (TeleOp) settings: the starting point for Refine. */
    static ThreeWheelRefine.Params current() {
        ThreeWheelConfig c = Constants.LOCALIZER_CONFIG_BETA;
        return new ThreeWheelRefine.Params(c.forwardTicksToInches.get(), c.strafeTicksToInches.get(),
                c.leftPodY.get(), c.rightPodY.get(), c.strafePodX.get());
    }

    static double[] currentDirs() {
        ThreeWheelConfig c = Constants.LOCALIZER_CONFIG_BETA;
        return new double[]{c.leftEncoderDirection.get(), c.rightEncoderDirection.get(), c.strafeEncoderDirection.get()};
    }

    private void loop(String which) throws InterruptedException, IOException {
        boolean one = which.equals("LOOP1");
        String notice = "";
        for (;;) {
            Inputs prep = inputs(one ? "Loop 1" : "Loop 3", view("prepare", which, notice, null));
            Inputs.Field<String> action = prep.s("Action").withDefault("start");
            awaitInputs(prep);
            if (!"start".equals(action.get())) return;
            String how = one
                    ? "From the start mark: forward ~48 in, turn ~180, forward back, turn ~180. Repeat " + fmt(set.loopRounds)
                      + " times. End on the start mark facing the way you started, then click Stop."
                    : "From the start mark: forward ~48 in, turn ~90 left, strafe back to the start, turn back ~90. End on the "
                      + "start mark facing the way you started, then click Stop.";
            List<long[]> rec = runOpMode(new Recorder(which, how, set));
            if (rec == null || rec.size() < 20) { notice = "Nothing was recorded. Start again."; continue; }
            double[] miss = ThreeWheelRefine.closure(rec, currentDirs(), current());
            String summary = String.format(Locale.ROOT, "With the current settings this loop ended %.2f in and %.1f° from the start",
                    Math.hypot(miss[0], miss[1]), Math.toDegrees(miss[2] / 48));
            ThreeWheelLog.add("%s recorded: %d samples · %s", which, rec.size(), summary);
            JsonObject pending = new JsonObject();
            pending.addProperty("summary", summary);
            pending.add("checks", JSON.toJsonTree(List.of("Only ending on the start mark, facing the same way, has to be exact.",
                    "Save it and do another, or go to Refined to see the corrected numbers.")));
            Inputs review = inputs("Review", view("review", which, "", pending));
            Inputs.Field<String> decision = review.s("Action").withDefault("save");
            awaitInputs(review);
            if ("restart".equals(decision.get())) continue;
            if (!"save".equals(decision.get())) return;
            (one ? set.loop1 : set.loop3).add(rec);
            save();
            ThreeWheelLog.add("%s saved (%d of them now)", which, (one ? set.loop1 : set.loop3).size());
            return;
        }
    }

    private void scale() throws InterruptedException, IOException {
        String notice = "";
        for (;;) {
            Inputs prep = inputs("Scale", view("prepare", "SCALE", notice, null));
            Inputs.Field<String> action = prep.s("Action").withDefault("start");
            awaitInputs(prep);
            if (!"start".equals(action.get())) return;
            List<long[]> legs = new ArrayList<>();
            for (int i = 1; i <= 6; i++) {
                String to = i % 2 == 1 ? "the far mark" : "the start mark";
                long[] leg = runOpMode(new Measure("SCALE", "leg " + i, "Leg " + i + " of 6: move to " + to + ", line up, then click On mark.", set));
                if (leg == null || Math.abs(leg[0]) + Math.abs(leg[1]) < 200) { notice = "Leg " + i + " didn't move. Start again."; legs = null; break; }
                legs.add(leg);
            }
            if (legs == null) continue;
            double[] dirs = currentDirs();
            double tpi = ThreeWheelRefine.ticksPerInchFromLegs(legs, dirs, set.scaleDistance);
            List<String> checks = new ArrayList<>();
            for (int i = 0; i < legs.size(); i++) {
                long[] g = legs.get(i);
                checks.add(String.format(Locale.ROOT, "Leg %d: %.2f in at this scale (left %+d, right %+d ticks)", i + 1,
                        Math.abs((g[0] * dirs[0] + g[1] * dirs[1]) / 2.0) / tpi, g[0], g[1]));
            }
            checks.add(String.format(Locale.ROOT, "Wheel spec (%.0f mm, %.0f counts): %.1f ticks/in · current TeleOp: %.1f ticks/in",
                    set.podWheelMm, set.countsPerRev, set.specTicksPerInch(), 1 / current().forwardInPerTick));
            String summary = String.format(Locale.ROOT, "%.1f ticks/in over 6 legs of %s in", tpi, fmt(set.scaleDistance));
            ThreeWheelLog.add("SCALE measured: %s", summary);
            for (String c : checks) ThreeWheelLog.add("  %s", c);
            JsonObject pending = new JsonObject();
            pending.addProperty("summary", summary);
            pending.add("checks", JSON.toJsonTree(checks));
            Inputs review = inputs("Review", view("review", "SCALE", "", pending));
            Inputs.Field<String> decision = review.s("Action").withDefault("save");
            awaitInputs(review);
            if ("restart".equals(decision.get())) continue;
            if (!"save".equals(decision.get())) return;
            set.scaleLegs = legs;
            save();
            ThreeWheelLog.add("SCALE saved: %s", summary);
            return;
        }
    }

    private void refined() {
        ThreeWheelRefine.Params cur = current();
        double[] dirs = currentDirs();
        ThreeWheelRefine.Params start = cur.copy();
        List<String> lines = new ArrayList<>();
        if (set.scaleLegs != null) {
            double tpi = ThreeWheelRefine.ticksPerInchFromLegs(set.scaleLegs, dirs, set.scaleDistance);
            double ratio = cur.strafeInPerTick / cur.forwardInPerTick;
            start.forwardInPerTick = 1 / tpi;
            start.strafeInPerTick = ratio / tpi;
            lines.add(String.format(Locale.ROOT, "Scale: %.1f ticks/in from the marks (spec %.1f, TeleOp now %.1f)", tpi, set.specTicksPerInch(), 1 / cur.forwardInPerTick));
        }
        start.leftPodY = set.tapeLeftY; start.rightPodY = set.tapeRightY; start.strafePodX = set.tapeStrafeX;
        List<List<long[]>> loops = new ArrayList<>();
        List<String> names = new ArrayList<>();
        for (int i = 0; i < set.loop1.size(); i++) { loops.add(set.loop1.get(i)); names.add("Loop 1 #" + (i + 1)); }
        for (int i = 0; i < set.loop3.size(); i++) { loops.add(set.loop3.get(i)); names.add("Loop 3 #" + (i + 1)); }
        ThreeWheelRefine.Params ref = start;
        if (!loops.isEmpty()) {
            ThreeWheelRefine.Result r = ThreeWheelRefine.solve(loops, names, dirs, start, set.tapeLeftY, set.tapeRightY, set.tapeStrafeX);
            ref = r.refined;
            lines.addAll(r.lines);
        }
        String dl = enc(dirs[0]), dr = enc(dirs[1]), ds = enc(dirs[2]);
        result("forwardTicksToInches (now)", cur.forwardInPerTick);
        result("forwardTicksToInches (refined)", ref.forwardInPerTick);
        result("strafeTicksToInches (now)", cur.strafeInPerTick);
        result("strafeTicksToInches (refined)", ref.strafeInPerTick);
        result("turnTicksToRadians (refined, = forward)", ref.forwardInPerTick);
        result("pod spacing (now, from TeleOp)", cur.leftPodY - cur.rightPodY);
        result("pod spacing (refined)", ref.leftPodY - ref.rightPodY);
        result("leftPodY / rightPodY (refined)", String.format(Locale.ROOT, "%+.4f / %+.4f", ref.leftPodY, ref.rightPodY));
        result("strafePodX (tape)", ref.strafePodX);
        String when = new java.text.SimpleDateFormat("yyyy-MM-dd h:mm a", Locale.US).format(new java.util.Date());
        String stock = "// Pedro Pathing three-wheel localizer, REFINED " + when + " on profile " + profile + " (stock Pedro 2.x)\n" +
                "public static ThreeWheelConstants localizerConstants = new ThreeWheelConstants()\n" +
                "        .forwardTicksToInches(" + ref.forwardInPerTick + ")\n" +
                "        .strafeTicksToInches(" + ref.strafeInPerTick + ")\n" +
                "        .turnTicksToInches(" + ref.forwardInPerTick + ")\n" +
                "        .leftPodY(" + r4(ref.leftPodY) + ")\n" +
                "        .rightPodY(" + r4(ref.rightPodY) + ")\n" +
                "        .strafePodX(" + r4(ref.strafePodX) + ")\n" +
                "        .leftEncoder_HardwareMapName(\"" + set.leftName + "\")\n" +
                "        .rightEncoder_HardwareMapName(\"" + set.rightName + "\")\n" +
                "        .strafeEncoder_HardwareMapName(\"" + set.strafeName + "\")\n" +
                "        .leftEncoderDirection(" + dl + ")\n" +
                "        .rightEncoderDirection(" + dr + ")\n" +
                "        .strafeEncoderDirection(" + ds + ");";
        String team = "// This team's Pedro (revhub ThreeWheelConfig), REFINED\n" +
                "c.leftPodY.set(" + r4(ref.leftPodY) + ");\nc.rightPodY.set(" + r4(ref.rightPodY) + ");\nc.strafePodX.set(" + r4(ref.strafePodX) + ");\n" +
                "c.forwardTicksToInches.set(" + ref.forwardInPerTick + ");\nc.strafeTicksToInches.set(" + ref.strafeInPerTick + ");\n" +
                "c.turnTicksToRadians.set(" + ref.forwardInPerTick + ");\n" +
                "c.leftEncoderDirection.set(" + dl + ");\nc.rightEncoderDirection.set(" + dr + ");\nc.strafeEncoderDirection.set(" + ds + ");";
        code(Language.JAVA, stock);
        StringBuilder text = new StringBuilder("Pedro Pathing three-wheel localizer, REFINED from the current TeleOp settings\nMeasured " + when + ", profile " + profile + "\n\n");
        text.append(String.format(Locale.ROOT, "                     now                    refined%n"));
        text.append(String.format(Locale.ROOT, "forwardTicksToInches %-22s %s%n", cur.forwardInPerTick, ref.forwardInPerTick));
        text.append(String.format(Locale.ROOT, "strafeTicksToInches  %-22s %s%n", cur.strafeInPerTick, ref.strafeInPerTick));
        text.append(String.format(Locale.ROOT, "turnTicksToRadians   %-22s %s%n", Constants.LOCALIZER_CONFIG_BETA.turnTicksToRadians.get(), ref.forwardInPerTick));
        text.append(String.format(Locale.ROOT, "leftPodY             %-22.4f %.4f%nrightPodY            %-22.4f %.4f%nstrafePodX           %-22.4f %.4f%n%n",
                cur.leftPodY, ref.leftPodY, cur.rightPodY, ref.rightPodY, cur.strafePodX, ref.strafePodX));
        for (String l : lines) text.append(l).append("\n");
        text.append("\n").append(stock).append("\n\n").append(team).append("\n");
        ThreeWheelLive.saveResults(text.toString());
        for (String l : lines) ThreeWheelLog.add("REFINED %s", l);
        ThreeWheelLog.add("REFINED: forward %.10f strafe %.10f spacing %.4f (L %+.4f R %+.4f) strafeX %+.4f",
                ref.forwardInPerTick, ref.strafeInPerTick, ref.leftPodY - ref.rightPodY, ref.leftPodY, ref.rightPodY, ref.strafePodX);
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
            s.addProperty("podWheelMm", set.podWheelMm);
            s.addProperty("countsPerRev", set.countsPerRev);
            s.addProperty("driveWheelMm", set.driveWheelMm);
            s.addProperty("scaleDistance", set.scaleDistance);
            s.addProperty("loopRounds", set.loopRounds);
            s.addProperty("specTicksPerInch", set.specTicksPerInch());
            s.addProperty("leftName", set.leftName);
            s.addProperty("rightName", set.rightName);
            s.addProperty("strafeName", set.strafeName);
            if (!set.loop1.isEmpty()) s.addProperty("LOOP1", set.loop1.size() + " saved");
            if (!set.loop3.isEmpty()) s.addProperty("LOOP3", set.loop3.size() + " saved");
            if (set.scaleLegs != null) s.addProperty("SCALE", String.format(Locale.ROOT, "%.1f ticks/in",
                    ThreeWheelRefine.ticksPerInchFromLegs(set.scaleLegs, currentDirs(), set.scaleDistance)));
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
            if (step.equals("SCALE")) return "Scale: " + leg;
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

    /** Records raw pod counts (from the start mark) for a Refine loop, with live pose at the current settings. */
    static final class Recorder extends TuningOpMode<List<long[]>> {
        private final String which;
        private final Set3 set;

        Recorder(String which, String instruction, Set3 set) {
            super(which.equals("LOOP1") ? "Loop 1" : "Loop 3", instruction, true);
            this.which = which;
            this.set = set;
        }

        @Override
        protected List<long[]> runTuningOpMode() {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            DcMotorEx[] pods = {hardwareMap.get(DcMotorEx.class, set.leftName), hardwareMap.get(DcMotorEx.class, set.rightName),
                    hardwareMap.get(DcMotorEx.class, set.strafeName)};
            ThreeWheelRefine.Params p = current();
            double[] dirs = currentDirs();
            waitForStart();
            long[] start = read(pods), last = new long[3];
            List<long[]> rec = new ArrayList<>();
            rec.add(new long[]{0, 0, 0});
            ThreeWheelLog.add("%s START at the mark · pod counts L%d R%d S%d", which, start[0], start[1], start[2]);
            long nextLive = 0, nextLog = System.nanoTime() + 1_000_000_000L;
            while (!isStopRequested() && rec.size() < 30000) {
                long[] raw = read(pods);
                if (isStopRequested()) break;    // never use a read that raced with Stop
                long[] d = {raw[0] - start[0], raw[1] - start[1], raw[2] - start[2]};
                if (Math.abs(d[0] - last[0]) > 2000 || Math.abs(d[1] - last[1]) > 2000 || Math.abs(d[2] - last[2]) > 2000) continue;
                if (Math.abs(d[0] - last[0]) + Math.abs(d[1] - last[1]) + Math.abs(d[2] - last[2]) >= 4) { rec.add(d); last = d; }
                long t = System.nanoTime();
                if (t - nextLive >= 0) {
                    double[] pose = ThreeWheelRefine.replay(rec, dirs, p);
                    JsonObject o = new JsonObject();
                    o.addProperty("active", true);
                    o.addProperty("title", which);
                    o.add("counts", JSON.toJsonTree(d));
                    o.addProperty("x", pose[0]);
                    o.addProperty("y", pose[1]);
                    o.addProperty("heading", Math.toDegrees(pose[2]));
                    o.addProperty("strafeCalibrated", true);
                    o.addProperty("fromStart", true);
                    ThreeWheelLive.publish(o.toString());
                    nextLive = t + 150_000_000L;
                }
                if (t - nextLog >= 0) {
                    ThreeWheelLog.add("%s SAMPLE · pod travel L%+d R%+d S%+d", which, d[0], d[1], d[2]);
                    nextLog = t + 1_000_000_000L;
                }
            }
            ThreeWheelLog.add("%s END · last pod travel L%+d R%+d S%+d · %d samples", which, last[0], last[1], last[2], rec.size());
            ThreeWheelLive.idle();
            return rec;
        }

        private static long[] read(DcMotorEx[] pods) {
            long[] out = new long[3];
            for (int i = 0; i < 3; i++) {
                long p = pods[i].getCurrentPosition();
                out[i] = pods[i].getDirection() == DcMotorSimple.Direction.REVERSE ? -p : p;
            }
            return out;
        }
    }
}
