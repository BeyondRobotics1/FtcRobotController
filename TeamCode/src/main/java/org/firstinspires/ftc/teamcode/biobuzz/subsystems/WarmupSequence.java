package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

/** One spin-up's transition from the initial Hub command to the normal shot controller. */
public final class WarmupSequence {
    public enum Mode { DIRECT, BOOST, TWO_STAGE }

    public static final double AUTO_TRANSITION_PERCENT = 95.0;
    // Shorten the high-feedforward stage when the drivetrain and both shooters can run together.
    public static final double TELEOP_TRANSITION_PERCENT = 85.0;

    // The measured 95% handoffs took 1.81-1.91 s. Allow extra time for drivetrain load.
    public static final long TWO_STAGE_TIMEOUT_MS = 2500;
    private static final long BOOST_MAX_DURATION_MS = 200;
    private static final double BOOST_HANDOFF_MARGIN_TICKS_PER_SECOND = 150.0;

    private final Mode mode;
    public final double handoffVelocity;
    private double handoffMs = -1;
    private double measuredAtHandoff;
    private boolean timedOut;

    public WarmupSequence(Mode mode, double shotTarget, double transitionPercent) {
        this.mode = mode;
        handoffVelocity = mode == Mode.TWO_STAGE
                ? shotTarget * transitionPercent / 100.0
                : shotTarget - BOOST_HANDOFF_MARGIN_TICKS_PER_SECOND;
    }

    public boolean inInitialStage() {
        return mode != Mode.DIRECT && handoffMs < 0;
    }

    /** Returns true exactly once, even if the velocity subsequently dips below the threshold. */
    public boolean handoff(double elapsedMs, double velocity) {
        if (!inInitialStage()) return false;
        boolean reached = Double.isFinite(velocity) && velocity >= handoffVelocity;
        long timeoutMs = mode == Mode.BOOST ? BOOST_MAX_DURATION_MS : TWO_STAGE_TIMEOUT_MS;
        if (!reached && elapsedMs < timeoutMs) return false;

        timedOut = !reached;
        handoffMs = elapsedMs;
        measuredAtHandoff = velocity;
        return true;
    }

    public boolean timedOut() {
        return timedOut;
    }

    public double getHandoffMs() {
        return handoffMs;
    }

    public double getMeasuredAtHandoff() {
        return measuredAtHandoff;
    }
}
