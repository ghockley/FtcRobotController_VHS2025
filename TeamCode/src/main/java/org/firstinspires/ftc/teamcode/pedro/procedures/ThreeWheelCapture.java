package org.firstinspires.ftc.teamcode.pedro.procedures;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;

/** Readings accepted in AutoTune for one Control Hub configuration and tuner setup. */
final class ThreeWheelCapture {
    enum Push {
        LEFT("Left"),
        RIGHT("Right"),
        STRAFE("Strafe");

        final String label;

        Push(String label) {
            this.label = label;
        }
    }

    final String profile;
    final List<String> ports;
    final double distance;
    final double podSeparation;
    final double strafePodDistance;
    private final EnumMap<Push, ResolutionMeasurement> pushes = new EnumMap<>(Push.class);
    List<Double> leftOffsets;
    List<Double> rightOffsets;
    Double turn;

    ThreeWheelCapture(String profile, List<String> ports, double distance,
                      double podSeparation, double strafePodDistance) {
        this.profile = profile;
        this.ports = List.copyOf(ports);
        this.distance = distance;
        this.podSeparation = podSeparation;
        this.strafePodDistance = strafePodDistance;
    }

    boolean canResume(String activeProfile) {
        return profile.equals(activeProfile) && !pushes.isEmpty();
    }

    ResolutionMeasurement push(Push stage) {
        return pushes.get(stage);
    }

    void savePush(Push stage, ResolutionMeasurement value) {
        pushes.put(stage, value);
        forgetRotations();
    }

    void repeatPush(Push stage) {
        pushes.remove(stage);
        forgetRotations();
    }

    void forgetRotations() {
        leftOffsets = null;
        rightOffsets = null;
        turn = null;
    }

    String summary() {
        List<String> lines = new ArrayList<>();
        for (Push stage : Push.values()) {
            ResolutionMeasurement reading = push(stage);
            if (reading != null) {
                lines.add(stage.label + ": " + describePush(reading, distance));
            }
        }
        if (leftOffsets != null) {
            lines.add("Left offset: " + describeOffset(leftOffsets));
        }
        if (rightOffsets != null) {
            lines.add("Right offset: " + describeOffset(rightOffsets));
        }
        if (turn != null) {
            lines.add(String.format(Locale.ROOT, "Turn multiplier: %.8f", turn));
        }
        return String.join("\n", lines);
    }

    static String describePush(ResolutionMeasurement reading, double distance) {
        return String.format(Locale.ROOT, "%+.0f ticks over %.2f in · %.2f ticks/in · %s · cross-axis %+.0f ticks",
                reading.primaryTicks, distance, reading.ticksPerInch,
                ThreeWheelTuner.direction(reading.direction), reading.crossTicks);
    }

    static String describeOffset(List<Double> offset) {
        return String.format(Locale.ROOT, "%+.2f in pod offset · %+.2f in strafe travel",
                offset.get(0), offset.get(1) * Math.PI);
    }
}
