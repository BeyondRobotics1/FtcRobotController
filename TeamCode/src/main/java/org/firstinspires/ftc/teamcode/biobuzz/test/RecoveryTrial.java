package org.firstinspires.ftc.teamcode.biobuzz.test;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation;

/** One operator-triggered burst. All times here are milliseconds since the feed command. */
final class RecoveryTrial {
    static final int FEED_LIMIT_MS = RevFeedCompensation.FEED_LIMIT_MS;
    static final int TAIL_MS = 1000;
    private static final int ASSIST_LIMIT_MS = 200;
    final RecoveryMetrics metrics;
    final BurstMetrics burst;
    final boolean assistEnabled;
    RevFeedCompensation rev;
    double feedEndMs = Double.NaN;
    boolean assisting;
    int assistCount;
    int assistTimeouts;
    private double assistStart;
    private int assistedDip;

    RecoveryTrial(double target, double dropThreshold, boolean assistEnabled) {
        metrics = new RecoveryMetrics(target, dropThreshold);
        burst = new BurstMetrics(target);
        this.assistEnabled = assistEnabled;
    }

    boolean feeding() {
        return Double.isNaN(feedEndMs);
    }

    boolean finished(double ms) {
        return !feeding() && ms - feedEndMs >= TAIL_MS;
    }

    void sample(double ms, boolean bumperHeld, double velocity, double volts, double amps,
                double feederVelocity) {
        if (feeding() && (!bumperHeld || ms >= FEED_LIMIT_MS)) feedEndMs = ms;
        burst.sample(ms, velocity, feederVelocity, feedEndMs);
        metrics.sample(ms, velocity, volts, amps);

        // At most one full-power interval per detected dip. No boost on startup or encoder loss.
        if (!assistEnabled || finished(ms) || !Double.isFinite(velocity) || velocity <= 0) {
            assisting = false;
            return;
        }
        if (assisting) {
            // A second hit within the same pulse cannot extend its deadline.
            assistedDip = metrics.count;
            if (velocity >= 0.96 * metrics.target) {
                assisting = false;
            } else if (ms - assistStart >= ASSIST_LIMIT_MS) {
                assisting = false;
                assistTimeouts++;
            }
            return;
        }
        if (metrics.count > assistedDip && !metrics.extraDip
                && velocity < 0.90 * metrics.target
                && ms - metrics.dips[metrics.count - 1].startMs <= 100) {
            assisting = true;
            assistStart = ms;
            assistedDip = metrics.count;
            assistCount++;
        }
    }
}
