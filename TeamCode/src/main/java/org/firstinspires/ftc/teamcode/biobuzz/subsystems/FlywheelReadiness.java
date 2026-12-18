package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import java.util.ArrayDeque;

/** Checks both target error and peak-to-peak speed variation over a rolling time window. */
public final class FlywheelReadiness {
    public static final long MAX_SAMPLE_GAP_NANOS = 75_000_000L;

    private static final class Sample {
        final long time;
        final double velocity;

        Sample(long time, double velocity) {
            this.time = time;
            this.velocity = velocity;
        }
    }

    private final ArrayDeque<Sample> samples = new ArrayDeque<>();
    private final double tolerance;
    private final double maxSpread;
    private final long windowNanos;
    private Sample windowStart;
    private double spread;
    private boolean ready;

    public FlywheelReadiness(double toleranceTicksPerSecond, double stableTimeSeconds,
                             double maxSpreadTicksPerSecond) {
        if (!Double.isFinite(toleranceTicksPerSecond) || toleranceTicksPerSecond < 0
                || !Double.isFinite(stableTimeSeconds) || stableTimeSeconds < 0
                || !Double.isFinite(maxSpreadTicksPerSecond) || maxSpreadTicksPerSecond < 0) {
            throw new IllegalArgumentException("Ready criteria must be finite and nonnegative");
        }
        tolerance = toleranceTicksPerSecond;
        maxSpread = maxSpreadTicksPerSecond;
        windowNanos = (long) (stableTimeSeconds * 1_000_000_000L);
    }

    /** Update with a monotonic timestamp in nanoseconds and velocities in ticks per second. */
    public void update(long now, double target, double velocity) {
        if (!Double.isFinite(target) || target <= 0 || !Double.isFinite(velocity)
                || Math.abs(target - velocity) > tolerance) {
            reset();
            return;
        }

        // A stalled OpMode loop is not evidence that the wheel stayed on target.
        if (!samples.isEmpty() && now - samples.getLast().time > MAX_SAMPLE_GAP_NANOS) {
            reset();
        }
        samples.addLast(new Sample(now, velocity));
        // Keep the sample at or just before the cutoff so irregular loops still span
        // the full settling interval.
        while (!samples.isEmpty() && now - samples.getFirst().time >= windowNanos) {
            windowStart = samples.removeFirst();
        }

        // Include intermediate peaks even when the first and last speeds match.
        double min = windowStart == null ? velocity : windowStart.velocity;
        double max = min;
        for (Sample sample : samples) {
            min = Math.min(min, sample.velocity);
            max = Math.max(max, sample.velocity);
        }
        spread = max - min;
        ready = windowStart != null && spread <= maxSpread;
    }

    void reset() {
        samples.clear();
        windowStart = null;
        spread = 0;
        ready = false;
    }

    public boolean isReady() {
        return ready;
    }

    public double getSpread() {
        return spread;
    }

    /** Least-squares velocity trend in ticks/s², or NaN until a full window is available. */
    public double getVelocitySlope() {
        if (windowStart == null) {
            return Double.NaN;
        }
        // Use the first sample as the origin to avoid subtracting large absolute timestamps.
        // Its (0, 0) contributes to the count only. Actual sample times allow uneven loops.
        int count = samples.size() + 1;
        double sumTime = 0;
        double sumVelocity = 0;
        double sumTimeSquared = 0;
        double sumTimeVelocity = 0;
        for (Sample sample : samples) {
            double time = sample.time - windowStart.time;
            double velocity = sample.velocity - windowStart.velocity;
            sumTime += time;
            sumVelocity += velocity;
            sumTimeSquared += time * time;
            sumTimeVelocity += time * velocity;
        }
        double denominator = count * sumTimeSquared - sumTime * sumTime;
        return denominator > 0
                ? (count * sumTimeVelocity - sumTime * sumVelocity) * 1_000_000_000.0 / denominator
                : Double.NaN;
    }
}
