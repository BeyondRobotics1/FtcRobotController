package org.firstinspires.ftc.teamcode.biobuzz.test;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.FlywheelReadiness;

/** Measurements for one spin-up, always relative to the final shooting velocity. */
final class WarmupMetrics {
    static final double STRICT_MAX_SPREAD = 30;
    static final double SLOPE_TOLERANCE = 40;
    static final double SLOPE_MAX_SPREAD = 60;
    static final double SLOPE_MAX_TICKS_PER_SECOND_SQUARED = 100;
    static final int SLOPE_WINDOW_MS = 200;
    private static final double STABLE_TIME_SECONDS = 0.15;
    private static final long PEAK_WINDOW_NANOS = 10_000_000_000L;
    private static final long POST_STRICT_WINDOW_NANOS = 1_000_000_000L;
    private final double shotTarget;
    // Each criterion sees the same timestamp and velocity, with its own in-band history.
    private final FlywheelReadiness strict = new FlywheelReadiness(40, STABLE_TIME_SECONDS, STRICT_MAX_SPREAD);
    private final FlywheelReadiness medium = new FlywheelReadiness(40, STABLE_TIME_SECONDS, 60);
    private final FlywheelReadiness relaxed = new FlywheelReadiness(60, STABLE_TIME_SECONDS, 80);
    private final FlywheelReadiness slopeWindow = new FlywheelReadiness(
            SLOPE_TOLERANCE, SLOPE_WINDOW_MS / 1000.0, SLOPE_MAX_SPREAD);
    private double velocitySlope = Double.NaN;
    double ninetyPercentMs = -1;
    double firstTargetMs = -1;
    double peakOvershootTicksPerSecond;
    double tenSecondPeakTicksPerSecond;
    double strictReadyMs = -1;
    double mediumReadyMs = -1;
    double relaxedReadyMs = -1;
    double slopeReadyMs = -1;
    boolean feedBeforeReady;
    boolean fed;
    private long lastSampleNanos;
    private long strictStartNanos = -1;
    private long readyNanos;
    double postStrictMinVelocity;
    double postStrictMaxVelocity;
    int firstSecondLosses;
    int totalLosses;

    WarmupMetrics(double shotTarget) {
        this.shotTarget = shotTarget;
    }

    void record(long elapsedNanos, double velocity, boolean inInitialStage) {
        boolean wasReady = strict.isReady();
        if (!inInitialStage) {
            // Continue reporting live readiness even after the first times are frozen.
            strict.update(elapsedNanos, shotTarget, velocity);
            medium.update(elapsedNanos, shotTarget, velocity);
            relaxed.update(elapsedNanos, shotTarget, velocity);
            slopeWindow.update(elapsedNanos, shotTarget, velocity);
            velocitySlope = slopeWindow.getVelocitySlope();
        }
        // The first feed ends the unloaded measurements, including an early timeout feed.
        if (fed) {
            return;
        }
        // Strict can qualify just below the setpoint, before the first actual crossing.
        if (firstTargetMs < 0 && Double.isFinite(velocity) && velocity >= shotTarget) {
            firstTargetMs = elapsedNanos / 1_000_000.0;
        }
        // The longer slope window can first qualify after the Strict warm-up has ended.
        if (slopeReadyMs < 0 && slopeReady()) {
            slopeReadyMs = elapsedNanos / 1_000_000.0;
        }
        if (elapsedNanos <= PEAK_WINDOW_NANOS && Double.isFinite(velocity)) {
            tenSecondPeakTicksPerSecond = Math.max(tenSecondPeakTicksPerSecond, velocity - shotTarget);
        }
        if (strictStartNanos >= 0) {
            recordAfterStrict(elapsedNanos, velocity, wasReady);
        } else if (Double.isFinite(velocity)) {
            recordWarmup(elapsedNanos, velocity);
        }
        lastSampleNanos = elapsedNanos;
    }

    private void recordWarmup(long elapsedNanos, double velocity) {
        double elapsedMs = elapsedNanos / 1_000_000.0;
        if (ninetyPercentMs < 0 && velocity >= 0.9 * shotTarget) {
            ninetyPercentMs = elapsedMs;
        }
        peakOvershootTicksPerSecond = Math.max(peakOvershootTicksPerSecond, velocity - shotTarget);
        if (relaxedReadyMs < 0 && relaxed.isReady()) {
            relaxedReadyMs = elapsedMs;
        }
        if (mediumReadyMs < 0 && medium.isReady()) {
            mediumReadyMs = elapsedMs;
        }
        if (strict.isReady()) {
            strictReadyMs = elapsedMs;
            strictStartNanos = elapsedNanos;
            postStrictMinVelocity = velocity;
            postStrictMaxVelocity = velocity;
        }
    }

    private void recordAfterStrict(long now, double velocity, boolean wasReady) {
        boolean lost = wasReady && !strict.isReady();
        if (lost) {
            totalLosses++;
        }
        long end = strictStartNanos + POST_STRICT_WINDOW_NANOS;
        // Weight each state by the time it held, clipping the final interval at one second.
        // A stalled loop cannot extend a ready reading past the detector's freshness limit.
        if (wasReady && lastSampleNanos < end) {
            readyNanos += Math.min(Math.min(now, end) - lastSampleNanos,
                    FlywheelReadiness.MAX_SAMPLE_GAP_NANOS);
        }
        if (now <= end) {
            if (lost) {
                firstSecondLosses++;
            }
            if (Double.isFinite(velocity)) {
                postStrictMinVelocity = Math.min(postStrictMinVelocity, velocity);
                postStrictMaxVelocity = Math.max(postStrictMaxVelocity, velocity);
            }
        }
    }

    boolean peakComplete() {
        return lastSampleNanos >= PEAK_WINDOW_NANOS;
    }

    boolean postStrictComplete() {
        return strictStartNanos >= 0 && lastSampleNanos - strictStartNanos >= POST_STRICT_WINDOW_NANOS;
    }

    double postStrictReadyPercent() {
        long duration = Math.min(lastSampleNanos - strictStartNanos, POST_STRICT_WINDOW_NANOS);
        return strictStartNanos < 0 || duration <= 0 ? Double.NaN : 100.0 * readyNanos / duration;
    }

    boolean strictReady() {
        return strict.isReady();
    }

    double strictSpread() {
        return strict.getSpread();
    }

    boolean mediumReady() {
        return medium.isReady();
    }

    boolean relaxedReady() {
        return relaxed.isReady();
    }

    boolean slopeReady() {
        return slopeWindow.isReady() && Math.abs(velocitySlope) <= SLOPE_MAX_TICKS_PER_SECOND_SQUARED;
    }

    double velocitySlope() {
        return velocitySlope;
    }

    void onFeed() {
        fed = true;
        feedBeforeReady = strictReadyMs < 0;
    }

    boolean warmupFinished() {
        return strictReadyMs >= 0 || feedBeforeReady;
    }
}
