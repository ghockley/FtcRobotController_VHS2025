package org.firstinspires.ftc.teamcode.controls;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.ArrayList;
import java.util.List;

/**
 * Button test for the control maps. Moves nothing: it only shows, on the Driver Station and on the Controls
 * page (http://192.168.43.1:10160), which buttons are pressed and what they do in the active map.
 */
@TeleOp(name = "Controls test (moves nothing)", group = "Utility")
public class ControlsTestOpMode extends OpMode {
    private ControlMap map;

    @Override
    public void init() {
        Controls.start(hardwareMap.appContext);
        map = Controls.library(hardwareMap.appContext).active();
        show();
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        show();
    }

    private void show() {
        Controls.publishLive(gamepad1, gamepad2, "Controls test");
        map = Controls.library(hardwareMap.appContext).active();   // follows a change made on the page
        telemetry.addData("Map", map.name);
        telemetry.addData("Page", "http://192.168.43.1:" + ControlsServer.PORT);
        List<String> doing = new ArrayList<>();
        for (ControlAction action : ControlAction.values()) {
            String binding = map.binding(action);
            if (ControlMap.NONE.equals(binding)) continue;
            boolean on;
            if (ControlMap.ALWAYS.equals(binding)) {
                on = true;
            } else if (action.kind == ControlAction.Kind.STICK) {
                ControlMap.Input input = ControlMap.Input.parse(binding);
                com.qualcomm.robotcore.hardware.Gamepad g = input == null ? null : input.pad == 1 ? gamepad1 : gamepad2;
                on = g != null && ("left_stick".equals(input.name)
                        ? Math.hypot(g.left_stick_x, g.left_stick_y) > 0.1
                        : Math.hypot(g.right_stick_x, g.right_stick_y) > 0.1);
            } else {
                on = ControlEngine.read(binding, gamepad1, gamepad2) > ControlEngine.TRIGGER_PRESSED;
            }
            if (on) doing.add(action.id + " (" + binding + ")");
        }
        telemetry.addData("Pressed", doing.isEmpty() ? "nothing" : doing.toString());
        telemetry.update();
    }
}
