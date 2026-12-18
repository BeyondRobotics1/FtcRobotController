package org.firstinspires.ftc.teamcode.biobuzz.test;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence.Mode;

/** Standalone checks of the trial sequence and the samples that qualify for readiness. */
public final class WarmupSequenceTest {
    public static void main(String[] args) {
        WarmupSequence direct = new WarmupSequence(Mode.DIRECT, 1456, 80);
        if (direct.inInitialStage() || direct.handoff(500, 1456)) {
            throw new AssertionError("Direct must start on settling gains");
        }
        WarmupSequence boost = new WarmupSequence(Mode.BOOST, 1456, 80);
        if (boost.handoff(199, 1305) || !boost.handoff(200, 1305) || boost.inInitialStage()) {
            throw new AssertionError("Boost duration changed");
        }
        boost = new WarmupSequence(Mode.BOOST, 1456, 80);
        if (!boost.handoff(120, 1306)) {
            throw new AssertionError("Boost must still allow an early handoff");
        }

        WarmupSequence twoStage = new WarmupSequence(Mode.TWO_STAGE, 1456, 80);
        if (twoStage.handoff(200, Double.NaN) || twoStage.handoff(1200, 1164)
                || !twoStage.inInitialStage() || !twoStage.handoff(1210, 1165)
                || twoStage.inInitialStage() || twoStage.handoff(1220, 1100)
                || twoStage.handoff(1300, 1400) || twoStage.getHandoffMs() != 1210
                || twoStage.getMeasuredAtHandoff() != 1165) {
            throw new AssertionError("Expected exactly one handoff at the first sample above 80%");
        }

        // With a 100% transition, in-band readings below target must not qualify early.
        twoStage = new WarmupSequence(Mode.TWO_STAGE, 1456, 100);
        WarmupMetrics metrics = new WarmupMetrics(1456);
        for (int ms = 0; ms <= 500; ms += 50) {
            double velocity = ms < 300 ? 1440 : 1456;
            twoStage.handoff(ms, velocity);
            metrics.record(ms * 1_000_000L, velocity, twoStage.inInitialStage());
        }
        if (twoStage.getHandoffMs() != 300 || metrics.firstTargetMs != 300
                || metrics.strictReadyMs != 450 || metrics.mediumReadyMs != 450
                || metrics.relaxedReadyMs != 450 || metrics.slopeReadyMs != 500) {
            throw new AssertionError("Readiness must start at handoff and times at trial start");
        }
        autoHandoff();
        System.out.println("Warm-up sequence checks passed");
    }

    private static void autoHandoff() {
        WarmupSequence normal = new WarmupSequence(Mode.TWO_STAGE, 1456,
                WarmupSequence.AUTO_TRANSITION_PERCENT);
        if (normal.handoff(1800, 1380) || !normal.handoff(1812, 1400)
                || normal.timedOut() || normal.handoff(2600, 1200)
                || normal.getHandoffMs() != 1812 || normal.getMeasuredAtHandoff() != 1400) {
            throw new AssertionError("Expected one velocity handoff at 95% of the shot target");
        }

        for (double lowVelocity : new double[]{1340, 0, Double.NaN}) {
            WarmupSequence slow = new WarmupSequence(Mode.TWO_STAGE, 1456,
                    WarmupSequence.AUTO_TRANSITION_PERCENT);
            WarmupMetrics metrics = new WarmupMetrics(1456);
            if (slow.handoff(2499, lowVelocity) || !slow.handoff(2500, lowVelocity)
                    || !slow.timedOut() || slow.inInitialStage() || slow.handoff(2600, 1456)) {
                throw new AssertionError("A low or missing velocity must hand off once at 2500 ms");
            }
            metrics.record(2_500_000_000L, lowVelocity, slow.inInitialStage());
            if (metrics.strictReady()) {
                throw new AssertionError("Handoff timeout must not grant readiness");
            }
        }

        WarmupSequence boundary = new WarmupSequence(Mode.TWO_STAGE, 1000, 95);
        if (!boundary.handoff(2500, 950) || boundary.timedOut()) {
            throw new AssertionError("Velocity wins when both handoff conditions are met");
        }
    }
}
