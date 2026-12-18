package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.TwoStageWarmup.Action.ACCELERATE;
import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.TwoStageWarmup.Action.HOLD;
import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.TwoStageWarmup.Action.SETTLE;

/** Standalone checks of the per-motor TeleOp warm-up state, without FTC hardware. */
public final class TwoStageWarmupTest {
    public static void main(String[] args) {
        checkModeThresholds();
        TwoStageWarmup pollen = new TwoStageWarmup();
        TwoStageWarmup nectar = new TwoStageWarmup();
        check(pollen, 0, 1400, 0, ACCELERATE);
        check(nectar, 0, 840, 0, ACCELERATE);
        check(nectar, 900, 840, 800, SETTLE);
        check(pollen, 900, 1400, 800, HOLD);
        if (!pollen.accelerating() || nectar.accelerating()) {
            throw new AssertionError("Each motor needs an independent handoff");
        }
        // A target change while spinning up changes the threshold but keeps the deadline.
        check(pollen, 1800, 1456, 1200, HOLD);
        check(pollen, 2499, 1596, 1340, HOLD);
        check(pollen, 2500, 1596, 1340, SETTLE);
        if (!pollen.sequence().timedOut()) throw new AssertionError("Timeout was extended");
        check(pollen, 2600, 1596, 800, HOLD);
        check(pollen, 2700, 1400, 1550, HOLD);
        check(pollen, 2800, 1456, 1400, HOLD);

        // Moving up from standby starts a new acceleration only when needed.
        check(nectar, 4000, 1596, 840, ACCELERATE);
        check(nectar, 5000, 1596, 1356, HOLD);
        check(nectar, 5100, 1596, 1357, SETTLE);
        check(nectar, 5200, 1596, 1000, HOLD);
        if (nectar.sequence().timedOut() || nectar.sequence().getHandoffMs() != 1100) {
            throw new AssertionError("Expected one velocity handoff after standby");
        }
        check(nectar, 5300, 1680, 1400, ACCELERATE);
        check(nectar, 5400, 840, 1500, SETTLE);
        check(nectar, 5500, 1680, 800, ACCELERATE);
        if (nectar.reset() != SETTLE || nectar.accelerating() || nectar.reset() != HOLD) {
            throw new AssertionError("Stop must cancel acceleration exactly once");
        }
        check(nectar, 9000, 1680, 0, ACCELERATE);
        check(nectar, 9010, 0, 10, SETTLE);
        check(nectar, 9020, 0, 0, HOLD);
        check(nectar, 9030, 1400, 1400, SETTLE);
        System.out.println("Two-stage TeleOp checks passed");
    }

    private static void checkModeThresholds() {
        TwoStageWarmup teleOp = new TwoStageWarmup();
        TwoStageWarmup auto = new TwoStageWarmup();
        double autoPercent = WarmupSequence.AUTO_TRANSITION_PERCENT;
        check(teleOp, 0, 1456, 0, ACCELERATE);
        check(teleOp, 1400, 1456, 1237, HOLD);
        check(teleOp, 1500, 1456, 1238, SETTLE);
        check(teleOp, 1800, 1456, 1384, HOLD);
        if (auto.update(0, 1456, 0, autoPercent) != ACCELERATE
                || auto.update(1_500_000_000L, 1456, 1238, autoPercent) != HOLD
                || auto.update(1_800_000_000L, 1456, 1383, autoPercent) != HOLD
                || auto.update(1_810_000_000L, 1456, 1384, autoPercent) != SETTLE) {
            throw new AssertionError("Auto must keep accelerating until 95% of target");
        }
    }

    private static void check(TwoStageWarmup motor, long ms, double target, double velocity,
                              TwoStageWarmup.Action expected) {
        TwoStageWarmup.Action actual = motor.update(ms * 1_000_000L, target, velocity,
                WarmupSequence.TELEOP_TRANSITION_PERCENT);
        if (actual != expected) {
            throw new AssertionError("At " + ms + " ms expected " + expected + ", got " + actual);
        }
    }
}
