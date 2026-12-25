package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Same open-loop transfer command for the match and ShooterRecoveryTest. */
public final class TransferPower {
    public static final double REFERENCE_VOLTS = 12.0;
    public static final int MIN_COMPENSATED_PERCENT = 65;
    public static final int MAX_COMPENSATED_PERCENT = 85;
    public static final long SAMPLE_PERIOD_NS = 40_000_000L;

    private TransferPower() {}

    public static double readVoltage(HardwareMap hardware) {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardware.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0) lowest = Math.min(lowest, volts);
        }
        return Double.isFinite(lowest) ? lowest : Double.NaN;
    }

    public static double compensated(int basePercent, double volts) {
        if (!Double.isFinite(volts) || volts <= 0) return basePercent / 100.0;
        double percent = basePercent * REFERENCE_VOLTS / volts;
        return Math.max(MIN_COMPENSATED_PERCENT, Math.min(MAX_COMPENSATED_PERCENT, percent)) / 100.0;
    }
}
