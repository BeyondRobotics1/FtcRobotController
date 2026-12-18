package org.firstinspires.ftc.teamcode.biobuzz.test;

/** Standalone JVM checks using simulated encoder samples for a 1456 ticks/s shot. */
public final class WarmupMetricsTest {
    public static void main(String[] args) {
        WarmupMetrics direct = new WarmupMetrics(1456);
        sample(direct, 100, 1310);
        sample(direct, 200, 1311);
        sample(direct, 300, 1456);
        sample(direct, 400, 1556);
        sample(direct, 500, 1460);
        for (int ms = 7850; ms <= 8000; ms += 50) {
            sample(direct, ms, 1455);
        }
        direct.onFeed();
        sample(direct, 8300, 1700);

        WarmupMetrics boost = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 150; ms += 50) {
            boost.record(ms * 1_000_000L, 1516, true);
        }
        for (int ms = 2850; ms <= 3000; ms += 50) {
            sample(boost, ms, 1450);
        }
        check(direct, 200, 300, 100, 8000);
        check(boost, 0, 0, 60, 3000);
        if (boost.relaxedReadyMs != 3000 || boost.mediumReadyMs != 3000) {
            throw new AssertionError("Boost samples must not qualify for readiness");
        }

        WarmupMetrics belowTarget = new WarmupMetrics(1456);
        sample(belowTarget, 250, 1445);
        sample(belowTarget, 310, 1450);
        sample(belowTarget, 365, 1450);
        sample(belowTarget, 420, 1450);
        sample(belowTarget, 500, 1490);
        check(belowTarget, 250, 500, 0, 420);

        WarmupMetrics timeout = new WarmupMetrics(1456);
        sample(timeout, 300, 1400);
        for (int ms = 3350; ms <= 3500; ms += 50) {
            sample(timeout, ms, ms == 3500 ? 1496 : 1440);
        }
        timeout.onFeed();
        sample(timeout, 3900, 1650);
        for (int ms = 4850; ms <= 5000; ms += 50) {
            sample(timeout, ms, 1456);
        }
        check(timeout, 300, 3500, 40, -1);
        if (timeout.mediumReadyMs != 3500 || timeout.relaxedReadyMs != 3500) {
            throw new AssertionError("Timeout erased a valid pre-feed time");
        }
        compareWindows();
        slopeWithUnevenSamples();
        slopeBeforeAndAfterStrict();
        slopeWindowResets();
        trackLateOvershootAndLosses();
        lateStrictReadiness();
        interruptedWindows();
        System.out.println("Warm-up measurements passed");
    }

    private static void slopeWithUnevenSamples() {
        for (int rate : new int[]{-200, -100, 0, 100, 200}) {
            WarmupMetrics trial = new WarmupMetrics(1456);
            for (int ms : new int[]{0, 30, 90, 130, 200}) {
                sample(trial, ms, 1456 + rate * (ms - 100) / 1000.0);
            }
            boolean expected = Math.abs(rate) <= 100;
            if (!Double.isFinite(trial.velocitySlope()) || Math.abs(trial.velocitySlope() - rate) > 1e-6
                    || trial.slopeReady() != expected || trial.slopeReadyMs != (expected ? 200 : -1)) {
                throw new AssertionError("Unexpected slope result for " + rate + " ticks/s²");
            }
        }

        // Matching endpoints obscure the trend in the interior samples.
        WarmupMetrics trend = new WarmupMetrics(1456);
        sample(trend, 0, 1456);
        sample(trend, 50, 1426);
        sample(trend, 100, 1456);
        sample(trend, 150, 1486);
        sample(trend, 200, 1456);
        if (trend.slopeReady() || trend.velocitySlope() != 120) {
            throw new AssertionError("Regression must include intermediate samples");
        }
    }

    private static void slopeBeforeAndAfterStrict() {
        WarmupMetrics noisy = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 200; ms += 50) {
            sample(noisy, ms, ms % 100 == 0 ? 1436 : 1476);
        }
        if (noisy.strictReady() || !noisy.slopeReady() || noisy.slopeReadyMs != 200) {
            throw new AssertionError("Flat trend with 40 ticks/s spread should qualify before Strict");
        }
        sample(noisy, 250, 1600);
        if (noisy.slopeReady() || noisy.slopeReadyMs != 200 || Double.isFinite(noisy.velocitySlope())) {
            throw new AssertionError("Keep the first time but clear live slope outside tolerance");
        }

        WarmupMetrics steady = new WarmupMetrics(1456);
        WarmupMetrics fed = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 150; ms += 50) {
            sample(steady, ms, 1456);
            sample(fed, ms, 1456);
        }
        if (!steady.strictReady() || steady.slopeReady() || steady.slopeReadyMs >= 0) {
            throw new AssertionError("Slope requires a full 200 ms");
        }
        fed.onFeed();
        sample(steady, 200, 1456);
        sample(fed, 200, 1456);
        if (steady.slopeReadyMs != 200 || fed.slopeReadyMs >= 0 || !fed.slopeReady()) {
            throw new AssertionError("Strict may precede Slope, and feeding freezes only the recorded time");
        }
    }

    private static void slopeWindowResets() {
        WarmupMetrics trial = new WarmupMetrics(1456);
        for (int ms = 0; ms < 200; ms += 50) {
            trial.record(ms * 1_000_000L, 1456, true);
        }
        for (int ms = 200; ms <= 400; ms += 50) {
            sample(trial, ms, ms % 100 == 0 ? 1416 : 1496);
        }
        if (trial.slopeReadyMs >= 0 || trial.velocitySlope() != 0) {
            throw new AssertionError("An 80 ticks/s spread must fail even with zero slope");
        }
        sample(trial, 500, 1456);
        sample(trial, 550, 1456);
        sample(trial, 600, Double.NaN);
        for (int ms = 650; ms <= 850; ms += 50) {
            sample(trial, ms, 1456);
        }
        if (trial.slopeReadyMs != 850) {
            throw new AssertionError("Invalid samples must restart the slope window");
        }
        sample(trial, 950, 1456);
        if (trial.slopeReady() || Double.isFinite(trial.velocitySlope())) {
            throw new AssertionError("A sampling gap must clear the slope window");
        }
    }

    private static void trackLateOvershootAndLosses() {
        WarmupMetrics trial = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 150; ms += 50) {
            sample(trial, ms, 1456);
        }
        // Strict is false on [185, 360) and [425, 610), i.e. 360 ms in total.
        sample(trial, 185, 1610);
        sample(trial, 200, 1600);
        for (int ms = 210; ms <= 410; ms += 50) {
            sample(trial, ms, 1456);
        }
        sample(trial, 425, 1350);
        for (int ms = 460; ms <= 1110; ms += 50) {
            sample(trial, ms, 1456);
        }
        // This loss falls outside the first second. Clip the preceding ready interval.
        sample(trial, 1160, 1700);
        if (!trial.postStrictComplete() || trial.postStrictReadyPercent() != 64.0
                || trial.postStrictMinVelocity != 1350 || trial.postStrictMaxVelocity != 1610
                || trial.firstSecondLosses != 2 || trial.totalLosses != 3
                || trial.peakOvershootTicksPerSecond != 0 || trial.tenSecondPeakTicksPerSecond != 244) {
            throw new AssertionError("Incorrect post-Strict timing, speed range or loss count");
        }
        sample(trial, 10000, 1756);
        sample(trial, 10001, 1900);
        if (!trial.peakComplete() || trial.tenSecondPeakTicksPerSecond != 300
                || trial.totalLosses != 3 || trial.postStrictReadyPercent() != 64.0) {
            throw new AssertionError("Later samples changed a completed window");
        }
    }

    private static void lateStrictReadiness() {
        WarmupMetrics trial = new WarmupMetrics(1456);
        trial.record(100_000_000L, 1556, true);
        sample(trial, 10010, 1700);
        for (int ms = 10050; ms <= 11200; ms += 50) {
            sample(trial, ms, 1456);
        }
        if (trial.strictReadyMs != 10200 || trial.tenSecondPeakTicksPerSecond != 100
                || !trial.postStrictComplete() || trial.postStrictReadyPercent() != 100.0
                || trial.totalLosses != 0) {
            throw new AssertionError("Post-Strict window must also work after ten seconds");
        }
    }

    private static void interruptedWindows() {
        WarmupMetrics trial = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 200; ms += 50) {
            sample(trial, ms, 1456);
        }
        trial.onFeed();
        sample(trial, 10100, 1700);
        if (trial.postStrictComplete() || trial.peakComplete() || trial.totalLosses != 0
                || trial.tenSecondPeakTicksPerSecond != 0 || trial.postStrictMaxVelocity != 1456
                || trial.postStrictReadyPercent() != 100.0) {
            throw new AssertionError("Feed must freeze partial measurements");
        }

        WarmupMetrics stalled = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 150; ms += 50) {
            sample(stalled, ms, 1456);
        }
        sample(stalled, 1150, 1456);
        if (stalled.postStrictReadyPercent() != 7.5 || stalled.firstSecondLosses != 1) {
            throw new AssertionError("A stale sample must not earn a full second of readiness");
        }
    }

    private static void compareWindows() {
        WarmupMetrics trial = new WarmupMetrics(1456);
        // First settle only within Relaxed, then alternate +/-30, then hold target.
        for (int ms = 100; ms <= 250; ms += 50) {
            sample(trial, ms, 1400);
        }
        sample(trial, 300, 1426);
        sample(trial, 350, 1486);
        sample(trial, 400, 1426);
        sample(trial, 450, 1486);
        if (trial.strictReady() || !trial.mediumReady() || !trial.relaxedReady()) {
            throw new AssertionError("Expected Medium and Relaxed only");
        }
        sample(trial, 500, 1456);
        sample(trial, 550, 1456);
        sample(trial, 600, 1456);
        sample(trial, 650, 1600);
        if (trial.strictReady() || trial.mediumReady() || trial.relaxedReady()
                || trial.relaxedReadyMs != 250 || trial.mediumReadyMs != 450
                || trial.strictReadyMs != 600) {
            throw new AssertionError("First times must survive loss of live readiness");
        }
    }

    private static void sample(WarmupMetrics trial, int ms, double velocity) {
        trial.record(ms * 1_000_000L, velocity, false);
    }

    private static void check(WarmupMetrics result, double ninety, double target,
                              double overshoot, double ready) {
        if (!result.warmupFinished() || result.ninetyPercentMs != ninety || result.firstTargetMs != target
                || result.peakOvershootTicksPerSecond != overshoot || result.strictReadyMs != ready
                || result.feedBeforeReady != (ready < 0)) {
            throw new AssertionError("Unexpected warm-up metrics for ready time " + ready);
        }
    }
}
