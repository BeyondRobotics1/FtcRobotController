package org.firstinspires.ftc.teamcode.biobuzz.test;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TransferPower;

/** Dashboard settings captured once per trial. Only the transfer motor uses velocity control. */
public final class FeedSettings {
    public enum Mode {
        POWER, VOLTAGE_COMPENSATED, VELOCITY;

        Mode next() {
            Mode[] modes = values();
            return modes[(ordinal() + 1) % modes.length];
        }
    }

    static final double REFERENCE_VOLTS = TransferPower.REFERENCE_VOLTS;
    static final int MIN_COMPENSATED_PERCENT = TransferPower.MIN_COMPENSATED_PERCENT;
    static final int MAX_COMPENSATED_PERCENT = TransferPower.MAX_COMPENSATED_PERCENT;
    // 28 encoder ticks/rev at 6000 motor RPM, before the external reduction.
    static final int MAX_TRANSFER_TPS = 2800;
    final Mode mode;
    final int intakePercent;
    final int transferPercent;
    final int targetTps;
    final String encoder;

    FeedSettings(Mode mode, int intakePercent, int transferPercent, int targetTps,
                 boolean useIntakeEncoder) {
        this.mode = mode;
        this.intakePercent = intakePercent;
        this.transferPercent = transferPercent;
        this.targetTps = targetTps;
        encoder = mode != Mode.VELOCITY && useIntakeEncoder ? "intake" : "transfer";
    }

    boolean valid() {
        if (intakePercent < 0 || intakePercent > 100) return false;
        if (mode == Mode.POWER) return transferPercent >= 0 && transferPercent <= 100;
        if (mode == Mode.VOLTAGE_COMPENSATED) {
            return transferPercent >= MIN_COMPENSATED_PERCENT && transferPercent <= MAX_COMPENSATED_PERCENT;
        }
        return mode == Mode.VELOCITY && targetTps > 0 && targetTps <= MAX_TRANSFER_TPS;
    }

    double intakePower() {
        return intakePercent / 100.0;
    }

    double transferPower(double volts) {
        return mode == Mode.VOLTAGE_COMPENSATED
                ? TransferPower.compensated(transferPercent, volts) : transferPercent / 100.0;
    }

    @Override
    public String toString() {
        return mode + "  " + intakePercent + "% / "
                + (mode == Mode.VELOCITY ? targetTps + " ticks/s" : transferPercent + "%")
                + (mode == Mode.VOLTAGE_COMPENSATED ? " @ " + REFERENCE_VOLTS + " V" : "");
    }
}
