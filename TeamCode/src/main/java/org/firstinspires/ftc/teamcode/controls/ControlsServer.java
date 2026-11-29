package org.firstinspires.ftc.teamcode.controls;

import android.content.Context;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.robot.RobotBase;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * The Controls page, on port 10160 of the Control Hub (http://192.168.43.1:10160 on robot Wi-Fi).
 * Its own small server, not part of Pedro's tuning page: that page only exists while the Tuning OpMode runs
 * and takes one browser at a time, so changing controls would mean starting the tuner.
 *
 *   GET  /                 the page (assets/controls/index.html, controls.js, controls.css)
 *   GET  /api/state        robot, build, active map, all maps, the action list
 *   GET  /api/live         the two gamepads, while an OpMode that publishes them runs (TeleOp, "Controls test")
 *   POST /api/save         body: one map as JSON (not a built-in name)
 *   POST /api/delete       body: {"name": "..."}
 *   POST /api/active       body: {"name": "..."}; TeleOp uses it from its next INIT
 * The laptop preview (tools/controls-preview) answers the same requests, so the page is the same file.
 */
public final class ControlsServer {
    public static final int PORT = 10160;
    private static Server server;

    private ControlsServer() {}

    static synchronized void start() {
        if (server != null) return;
        try {
            server = new Server();
            server.start(NanoHTTPD.SOCKET_READ_TIMEOUT, true);
            RobotLog.ii(Controls.TAG, "Controls page on port %d", PORT);
        } catch (java.net.BindException e) {
            server = null;   // another copy already serves the port
        } catch (Exception e) {
            server = null;
            RobotLog.ww(Controls.TAG, "Controls page not started: %s", e.toString());
        }
    }

    static String robotName() {
        Context c = Controls.context();
        try {
            return c == null ? "unknown" : String.valueOf(RobotBase.robotIdFor(RobotBase.controlHubSerial(), ""));
        } catch (Throwable t) {
            return "unknown";
        }
    }

    private static final class Server extends NanoHTTPD {
        Server() { super(PORT); }

        @Override
        public Response serve(IHTTPSession session) {
            Response r;
            try {
                r = route(session);
            } catch (Exception e) {
                RobotLog.ww(Controls.TAG, "page request %s failed: %s", session.getUri(), e.toString());
                r = json(Response.Status.INTERNAL_ERROR, "{\"error\":" + ControlsLibrary.quote(e.toString()) + "}");
            }
            r.addHeader("Cache-Control", "no-store");
            return r;
        }

        private Response route(IHTTPSession session) throws IOException, ResponseException {
            String uri = session.getUri();
            Context c = Controls.context();
            if (session.getMethod() == Method.GET) {
                if ("/".equals(uri) || "/index.html".equals(uri)) return file(c, "index.html", "text/html; charset=utf-8");
                if ("/controls.js".equals(uri)) return file(c, "controls.js", "application/javascript; charset=utf-8");
                if ("/controls.css".equals(uri)) return file(c, "controls.css", "text/css; charset=utf-8");
                if ("/api/live".equals(uri)) {
                    return json(Response.Status.OK, System.getProperty("team3861.controls.live", "{\"opMode\":\"\",\"time\":0,\"pads\":{}}"));
                }
                if ("/api/state".equals(uri)) {
                    return json(Response.Status.OK, Controls.library(c).stateJson(robotName(), version(),
                            Controls.asset(c, Controls.ASSET_DIR + "/actions.json")));
                }
            } else if (session.getMethod() == Method.POST) {
                String body = body(session);
                ControlsLibrary library = Controls.library(c);
                String error;
                if ("/api/save".equals(uri)) {
                    try {
                        error = library.save(ControlMap.fromJson(body));
                    } catch (RuntimeException e) {
                        error = "Not a control map: " + e.getMessage();
                    }
                } else if ("/api/delete".equals(uri)) {
                    error = library.delete(name(body));
                } else if ("/api/active".equals(uri)) {
                    error = library.setActive(name(body));
                    if (error == null) RobotLog.ii(Controls.TAG, "Active control map: %s", name(body));
                } else {
                    return notFound();
                }
                return json(error == null ? Response.Status.OK : Response.Status.BAD_REQUEST,
                        error == null ? "{\"ok\":true}" : "{\"error\":" + ControlsLibrary.quote(error) + "}");
            }
            return notFound();
        }

        private static String version() {
            String v = BuildConfig.VERSION_NAME;
            return v.substring(v.lastIndexOf('_') + 1);
        }

        private static String name(String body) {
            try {
                return new com.google.gson.Gson().fromJson(body, com.google.gson.JsonObject.class).get("name").getAsString();
            } catch (RuntimeException e) {
                return "";
            }
        }

        private static String body(IHTTPSession session) throws IOException, ResponseException {
            Map<String, String> files = new HashMap<>();
            session.parseBody(files);
            String text = files.get("postData");
            return text == null ? "" : text;
        }

        private Response file(Context c, String name, String mime) throws IOException {
            if (c == null) return newFixedLengthResponse(Response.Status.SERVICE_UNAVAILABLE, "text/plain", "Robot app still starting");
            try (InputStream in = c.getAssets().open(Controls.ASSET_DIR + "/" + name)) {
                return newFixedLengthResponse(Response.Status.OK, mime, new String(Controls.readAll(in), StandardCharsets.UTF_8));
            }
        }

        private Response json(Response.Status status, String text) {
            return newFixedLengthResponse(status, "application/json; charset=utf-8", text);
        }

        private Response notFound() {
            return newFixedLengthResponse(Response.Status.NOT_FOUND, "text/plain", "Not found");
        }
    }
}
