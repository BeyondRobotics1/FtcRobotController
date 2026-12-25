package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

/** One bounded REV setpoint increase per four-pollen burst. Beams measure occupancy. */
public final class RevFeedCompensation {
    public enum Mode { BASELINE, BEAM, TIMED }
    public static final int FEED_LIMIT_MS = 2000;
    static final int MAX_DURATION_MS = 300;
    private static final int FULL = 0b1111;
    private static final int SHOOTER_END = 0b0011;
    private final double nominal;
    public final int offset;
    public final Mode mode;
    public final int delayMs;
    public final int durationMs;
    public double peakRequested;
    private boolean startedFull;
    private boolean closed;
    public double startMs = Double.NaN;
    public double endMs = Double.NaN;
    public double clearMs = Double.NaN;
    public double clearSpeed = Double.NaN;
    public double peakAfterClear = Double.NaN;

    public RevFeedCompensation(double nominal, Mode mode, int offset, int delayMs, int durationMs) {
        this.nominal = nominal;
        this.mode = mode;
        this.offset = mode == Mode.BASELINE ? 0 : offset;
        this.delayMs = mode == Mode.TIMED ? delayMs : 0;
        this.durationMs = mode == Mode.TIMED ? durationMs : MAX_DURATION_MS;
        peakRequested = nominal;
    }

    public boolean valid() {
        return mode == Mode.BASELINE || (offset >= 1 && offset <= 100
                && delayMs >= 0 && durationMs >= 1 && durationMs <= 500
                && delayMs <= FEED_LIMIT_MS - durationMs);
    }

    boolean active() {
        return Double.isFinite(startMs) && !closed;
    }

    public double update(double ms, int mask, double speed, boolean feeding) {
        if (ms == 0) startedFull = mask == FULL;
        if (startedFull && mask == 0) {
            if (Double.isNaN(clearMs)) {
                clearMs = ms;
                clearSpeed = peakAfterClear = speed;
            }
            peakAfterClear = Math.max(peakAfterClear, speed);
        } else {
            // A ball can re-enter the channel. Only report the last uninterrupted clearance.
            clearMs = clearSpeed = peakAfterClear = Double.NaN;
        }

        if (!startedFull || offset == 0 || closed || !valid()) return nominal;
        // Use the feed clock, so a delayed sample cannot extend the timed window.
        boolean timed = mode == Mode.TIMED;
        boolean expired = timed ? ms >= delayMs + durationMs : active() && ms - startMs >= durationMs;
        if (!feeding || mask == 0 || !Double.isFinite(speed) || speed <= 0
                || expired || (active() && speed >= (timed ? nominal + offset : nominal))) {
            if (active()) endMs = ms;
            closed = true;
        } else if (!active() && (timed ? ms >= delayMs && speed < nominal + offset
                : mask == SHOOTER_END && speed < nominal - 40)) {
            startMs = ms;
        }
        return active() ? nominal + offset : nominal;
    }
}
