package org.firstinspires.ftc.teamcode.controls;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The control maps on one robot: the built-in ones (Normal, Solo, ...) plus the ones made on the Controls page,
 * and which one TeleOp uses.
 *
 * <p>Which map is active: the build picks the starting map ({@code gradlew -Pcontrols=solo}, default normal).
 * A map picked on the Controls page wins until a build with a different starting map is installed, so
 * installing a Solo build always starts in Solo.
 */
public final class ControlsLibrary {
    /** Where the edited maps and the choice are kept (SharedPreferences on the robot, a map in tests). */
    public interface Storage {
        String get(String key);
        void put(String key, String value);
    }

    static final String KEY_MAPS = "maps";
    static final String KEY_ACTIVE = "active";
    static final String KEY_ACTIVE_BUILD = "activeBuild";
    static final int MAX_MAPS = 20;

    private final List<ControlMap> builtIns;
    private final Storage storage;
    private final String buildDefault;

    public ControlsLibrary(List<ControlMap> builtIns, Storage storage, String buildDefault) {
        this.builtIns = builtIns;
        for (ControlMap m : builtIns) m.builtIn = true;
        this.storage = storage;
        this.buildDefault = buildDefault == null ? "normal" : buildDefault;
    }

    public String buildDefault() { return buildDefault; }

    public List<ControlMap> builtIns() { return builtIns; }

    public List<ControlMap> userMaps() {
        List<ControlMap> out = new ArrayList<>();
        String json = storage.get(KEY_MAPS);
        if (json == null || json.isEmpty()) return out;
        try {
            JsonArray array = new com.google.gson.Gson().fromJson(json, JsonArray.class);
            for (JsonElement e : array) {
                try {
                    out.add(ControlMap.fromJson(e.toString()));
                } catch (RuntimeException ignored) {
                    // skip a damaged entry, keep the rest
                }
            }
        } catch (RuntimeException ignored) {
            // damaged list: behave as if there were no edited maps
        }
        return out;
    }

    public List<ControlMap> all() {
        List<ControlMap> out = new ArrayList<>(builtIns);
        out.addAll(userMaps());
        return out;
    }

    public ControlMap find(String name) {
        if (name == null) return null;
        for (ControlMap m : all()) if (m.name != null && m.name.equalsIgnoreCase(name.trim())) return m;
        return null;
    }

    /** The build's starting map (falls back to the first built-in one). */
    public ControlMap buildDefaultMap() {
        ControlMap m = null;
        for (ControlMap b : builtIns) if (b.name.equalsIgnoreCase(buildDefault)) m = b;
        return m != null ? m : builtIns.get(0);
    }

    public ControlMap active() {
        String name = storage.get(KEY_ACTIVE);
        if (name != null && buildDefault.equalsIgnoreCase(storage.get(KEY_ACTIVE_BUILD))) {
            ControlMap m = find(name);
            if (m != null && m.errors().isEmpty()) return m;
        }
        return buildDefaultMap();
    }

    /** Returns null when done, else what is wrong. */
    public String setActive(String name) {
        ControlMap m = find(name);
        if (m == null) return "No map called \"" + name + "\".";
        List<String> errors = m.errors();
        if (!errors.isEmpty()) return errors.get(0);
        storage.put(KEY_ACTIVE, m.name);
        storage.put(KEY_ACTIVE_BUILD, buildDefault);
        return null;
    }

    /** Saves a new or edited map. Built-in maps can't be changed (copy them under a new name). */
    public String save(ControlMap map) {
        List<String> errors = map.errors();
        if (!errors.isEmpty()) return errors.get(0);
        map.name = map.name.trim();
        for (ControlMap b : builtIns) {
            if (b.name.equalsIgnoreCase(map.name)) return "\"" + b.name + "\" is built in: save the copy under a new name.";
        }
        List<ControlMap> maps = userMaps();
        boolean replaced = false;
        for (int i = 0; i < maps.size(); i++) {
            if (maps.get(i).name.equalsIgnoreCase(map.name)) {
                maps.set(i, map);
                replaced = true;
            }
        }
        if (!replaced) {
            if (maps.size() >= MAX_MAPS) return "Too many maps (" + MAX_MAPS + "): delete one first.";
            maps.add(map);
        }
        write(maps);
        return null;
    }

    public String delete(String name) {
        for (ControlMap b : builtIns) {
            if (b.name.equalsIgnoreCase(name)) return "\"" + b.name + "\" is built in and can't be deleted.";
        }
        List<ControlMap> maps = userMaps();
        boolean removed = maps.removeIf(m -> m.name.equalsIgnoreCase(name));
        if (!removed) return "No map called \"" + name + "\".";
        write(maps);
        String active = storage.get(KEY_ACTIVE);
        if (active != null && active.equalsIgnoreCase(name)) storage.put(KEY_ACTIVE, "");
        return null;
    }

    private void write(List<ControlMap> maps) {
        StringBuilder s = new StringBuilder("[");
        for (ControlMap m : maps) s.append(s.length() > 1 ? "," : "").append(m.toJson());
        storage.put(KEY_MAPS, s.append(']').toString());
    }

    /** Everything the Controls page shows, as JSON. */
    public String stateJson(String robot, String version, String actionsJson) {
        ControlMap active = active();
        StringBuilder s = new StringBuilder("{");
        s.append("\"robot\":").append(quote(robot)).append(',');
        s.append("\"version\":").append(quote(version)).append(',');
        s.append("\"buildDefault\":").append(quote(buildDefaultMap().name)).append(',');
        s.append("\"active\":").append(quote(active.name)).append(',');
        s.append("\"actions\":").append(actionsJson == null ? "[]" : actionsJson).append(',');
        s.append("\"maps\":[");
        boolean first = true;
        for (ControlMap m : all()) {
            String json = m.toJson();
            json = json.substring(0, json.lastIndexOf('}')).trim() + ",\"builtIn\":" + m.builtIn + "}";
            s.append(first ? "" : ",").append(json);
            first = false;
        }
        return s.append("]}").toString();
    }

    static String quote(String text) {
        if (text == null) return "null";
        StringBuilder s = new StringBuilder("\"");
        for (char c : text.toCharArray()) {
            if (c == '"' || c == '\\') s.append('\\').append(c);
            else if (c < 0x20) s.append(String.format(Locale.ROOT, "\\u%04x", (int) c));
            else s.append(c);
        }
        return s.append('"').toString();
    }
}
