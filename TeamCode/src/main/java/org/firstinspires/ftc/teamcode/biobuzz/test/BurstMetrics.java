package org.firstinspires.ftc.teamcode.biobuzz.test;

/** Whole-burst measurements independent of how many individual dips can be resolved. */
final class BurstMetrics {
    private static final double MOTOR_TICKS_PER_REV = 28;
    private static final double REDUCTION = (60.0 / 24) * (24.0 / 20);
    private static final double WHEEL_DIAMETER_MM = 32;

    private final double target;
    private double lastMs = Double.NaN;
    private double previousSpeed = Double.NaN;
    private int intervals;
    private double totalIntervalMs;
    double intervalMs = Double.NaN;
    double maxGapMs;
    double startSpeed = Double.NaN;
    double minimum = Double.NaN;
    double deficitTicks;
    double feederTicksPerSecond = Double.NaN;
    double peakFeederTicksPerSecond = Double.NaN;
    double transferAmps = Double.NaN;
    double peakTransferAmps = Double.NaN;
    double transferErrorTps = Double.NaN;
    double transfer90Ms = Double.NaN;
    double transferPowerPercent = Double.NaN;
    double minTransferPercent = Double.NaN;
    double maxTransferPercent = Double.NaN;
    double transferControlVolts = Double.NaN;
    boolean voltageFallback;
    double beam1ClearMs = Double.NaN;
    double beam1ClearSpeed = Double.NaN;
    private boolean beam1Occupied;
    double postFeed95Ms = Double.NaN;
    double postFeed98Ms = Double.NaN;
    double postFeedReadyMs = Double.NaN;

    BurstMetrics(double target) {
        this.target = target;
    }

    static double surfaceMmPerSecond(double motorTicksPerSecond) {
        return Math.abs(motorTicksPerSecond) * Math.PI * WHEEL_DIAMETER_MM
                / (MOTOR_TICKS_PER_REV * REDUCTION);
    }

    double meanIntervalMs() {
        return intervals == 0 ? Double.NaN : totalIntervalMs / intervals;
    }

    double speedLoss() {
        return startSpeed - minimum;
    }

    // Sampled before the feed stop command. Keep tail current out of the loaded peak.
    void recordTransferCurrent(double amps, boolean feeding) {
        transferAmps = Double.isFinite(amps) && amps >= 0 ? amps : Double.NaN;
        if (feeding && Double.isFinite(transferAmps)
                && (Double.isNaN(peakTransferAmps) || transferAmps > peakTransferAmps)) {
            peakTransferAmps = transferAmps;
        }
    }

    // Keep the last command between electrical samples, and the range for the completed burst.
    void recordTransferPower(double power, double volts, FeedSettings.Mode mode) {
        transferPowerPercent = power * 100;
        if (Double.isNaN(minTransferPercent) || transferPowerPercent < minTransferPercent) {
            minTransferPercent = transferPowerPercent;
        }
        if (Double.isNaN(maxTransferPercent) || transferPowerPercent > maxTransferPercent) {
            maxTransferPercent = transferPowerPercent;
        }
        if (mode == FeedSettings.Mode.VOLTAGE_COMPENSATED) {
            transferControlVolts = volts;
            if (!Double.isFinite(volts) || volts <= 0) voltageFallback = true;
        }
    }

    void recordTransferVelocity(double ms, double velocity, int targetTps, boolean feeding) {
        transferErrorTps = feeding && Double.isFinite(velocity) ? targetTps - velocity : Double.NaN;
        if (feeding && Double.isNaN(transfer90Ms) && Double.isFinite(velocity)
                && velocity >= 0.9 * targetTps) {
            transfer90Ms = ms;
        }
    }

    // Beam 1 is closest to the shooter. Its last falling edge is a timing reference only.
    void recordBeam1(double ms, int mask, double speed) {
        boolean occupied = (mask & 1) != 0;
        if (occupied) {
            beam1ClearMs = beam1ClearSpeed = Double.NaN;
        } else if (beam1Occupied) {
            beam1ClearMs = ms;
            beam1ClearSpeed = speed;
        }
        beam1Occupied = occupied;
    }

    void sample(double ms, double speed, double feederVelocity, double feedEndMs) {
        if (Double.isFinite(lastMs)) {
            intervalMs = ms - lastMs;
            maxGapMs = Math.max(maxGapMs, intervalMs);
            totalIntervalMs += intervalMs;
            intervals++;
        }
        lastMs = ms;
        feederTicksPerSecond = Double.isFinite(feederVelocity)
                ? Math.abs(feederVelocity) : Double.NaN;
        boolean inBurst = Double.isNaN(feedEndMs) || ms <= feedEndMs;
        if (inBurst && feederTicksPerSecond > 0
                && (Double.isNaN(peakFeederTicksPerSecond)
                || feederTicksPerSecond > peakFeederTicksPerSecond)) {
            peakFeederTicksPerSecond = feederTicksPerSecond;
        }
        if (!Double.isFinite(speed) || speed <= 0) {
            previousSpeed = Double.NaN;
            return;
        }
        // Include the last loaded sample taken just before the stop command.
        if (inBurst) {
            if (Double.isNaN(startSpeed)) startSpeed = minimum = speed;
            minimum = Math.min(minimum, speed);
            // Integrate the positive speed deficit in ticks. Overshoot cannot cancel a loss.
            if (Double.isFinite(previousSpeed)) {
                deficitTicks += (Math.max(0, target - previousSpeed) + Math.max(0, target - speed))
                        * intervalMs / 2000.0;
            }
            previousSpeed = speed;
        }
        if (Double.isFinite(feedEndMs)) {
            double elapsed = ms - feedEndMs;
            postFeed95Ms = crossing(speed >= 0.95 * target, postFeed95Ms, elapsed);
            postFeed98Ms = crossing(speed >= 0.98 * target, postFeed98Ms, elapsed);
        }
    }

    // A late hit can arrive after the trigger closes. Discard crossings before that hit.
    void recordReadiness(double ms, double feedEndMs, boolean ready) {
        if (Double.isFinite(feedEndMs)) {
            postFeedReadyMs = crossing(ready, postFeedReadyMs, ms - feedEndMs);
        }
    }

    private static double crossing(boolean reached, double previous, double elapsed) {
        if (!reached) return Double.NaN;
        return Double.isNaN(previous) ? elapsed : previous;
    }
}
