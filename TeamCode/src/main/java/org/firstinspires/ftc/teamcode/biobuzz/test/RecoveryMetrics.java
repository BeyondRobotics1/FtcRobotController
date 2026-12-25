package org.firstinspires.ftc.teamcode.biobuzz.test;

import java.util.ArrayDeque;

/** One burst, timed from the feed command. Dips are estimates, not exit-sensor events. */
final class RecoveryMetrics {
    static final int MAX_SHOTS = 4;
    static final double DEFAULT_DROP_TICKS_PER_SECOND = 60;
    static final int FALL_WINDOW_MS = 40;
    static final int MIN_INTERVAL_MS = 25;
    static final double REARM_RISE = 20; // ticks/s above the previous trough

    static final class Dip {
        final double startMs;
        final double preSpeed;
        final double intervalMs;
        double minimum;
        double minimumMs;
        double to95Ms = Double.NaN;
        double to98Ms = Double.NaN;

        Dip(double ms, double peak, Dip previous) {
            startMs = ms;
            preSpeed = peak;
            intervalMs = previous == null ? Double.NaN : ms - previous.startMs;
            minimum = Double.POSITIVE_INFINITY;
        }

        // Measure recovery from the latest, deepest trough, never across the next shot.
        void sample(double ms, double speed, double target) {
            if (speed < minimum) {
                minimum = speed;
                minimumMs = ms;
                to95Ms = to98Ms = Double.NaN;
            }
            if (Double.isNaN(to95Ms) && speed >= target * 0.95) to95Ms = ms - minimumMs;
            if (Double.isNaN(to98Ms) && speed >= target * 0.98) to98Ms = ms - minimumMs;
        }
    }

    final double target;
    final double dropThreshold;
    final Dip[] dips = new Dip[MAX_SHOTS];
    int count;
    boolean extraDip;
    double minVoltage = Double.NaN;
    double peakAmps = Double.NaN;
    private static final class Peak {
        final double ms;
        final double speed;

        Peak(double ms, double speed) {
            this.ms = ms;
            this.speed = speed;
        }
    }

    private final ArrayDeque<Peak> peaks = new ArrayDeque<>();

    RecoveryMetrics(double target, double dropThreshold) {
        this.target = target;
        this.dropThreshold = dropThreshold;
    }

    void sample(double ms, double speed, double volts, double amps) {
        if (volts > 0 && Double.isFinite(volts) && (Double.isNaN(minVoltage) || volts < minVoltage)) {
            minVoltage = volts;
        }
        if (amps >= 0 && Double.isFinite(amps) && (Double.isNaN(peakAmps) || amps > peakAmps)) {
            peakAmps = amps;
        }
        if (!Double.isFinite(speed) || speed <= 0) {
            peaks.clear();
            return;
        }

        Dip current = count == 0 ? null : dips[count - 1];
        if (extraDip) return;

        // Require a real rebound, but allow the next hit before full recovery.
        while (!peaks.isEmpty() && ms - peaks.getFirst().ms > FALL_WINDOW_MS) {
            peaks.removeFirst();
        }
        if (!peaks.isEmpty() || current == null || speed >= current.minimum + REARM_RISE) {
            // Keep the highest speed in the rolling window even when an older peak expires.
            while (!peaks.isEmpty() && speed >= peaks.getLast().speed) {
                peaks.removeLast();
            }
            peaks.addLast(new Peak(ms, speed));
            double peak = peaks.getFirst().speed;
            if (peak - speed >= dropThreshold && speed < target - 40
                    && (current == null || ms - current.startMs >= MIN_INTERVAL_MS)) {
                if (count == MAX_SHOTS) {
                    extraDip = true;
                    return;
                }
                current = new Dip(ms, peak, current);
                dips[count++] = current;
                peaks.clear();
            }
        }
        if (current != null) current.sample(ms, speed, target);
    }
}
