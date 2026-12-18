package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

/** Tracks one flywheel's two-stage warm-up across changes in shooting zone. */
final class TwoStageWarmup {
    enum Action { ACCELERATE, SETTLE, HOLD }

    private WarmupSequence sequence;
    private long startNanos;
    private double target;

    Action update(long nowNanos, double selectedTarget, double velocity, double transitionPercent) {
        if (selectedTarget <= 0) {
            return reset();
        }
        if (target != selectedTarget) {
            boolean starting = target == 0;
            boolean increasing = selectedTarget > target;
            target = selectedTarget;
            WarmupSequence next = new WarmupSequence(WarmupSequence.Mode.TWO_STAGE,
                    target, transitionPercent);
            if (accelerating()) {
                // Retarget without extending the original timeout as the robot moves.
                sequence = next;
            } else if (increasing && !next.handoff(0, velocity)) {
                sequence = next;
                startNanos = nowNanos;
                return Action.ACCELERATE;
            } else {
                sequence = starting ? next : null;
                return starting ? Action.SETTLE : Action.HOLD;
            }
        }
        if (accelerating() && sequence.handoff(elapsedMs(nowNanos), velocity)) {
            return Action.SETTLE;
        }
        return Action.HOLD;
    }

    Action reset() {
        boolean accelerating = accelerating();
        sequence = null;
        target = 0;
        return accelerating ? Action.SETTLE : Action.HOLD;
    }

    boolean accelerating() {
        return sequence != null && sequence.inInitialStage();
    }

    double elapsedMs(long nowNanos) {
        return (nowNanos - startNanos) / 1_000_000.0;
    }

    WarmupSequence sequence() {
        return sequence;
    }
}
