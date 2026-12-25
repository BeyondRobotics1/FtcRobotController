package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.DoubleSupplier;

/** Match feeding. The caller owns the trigger and the intake mode outside a burst. */
@Config
public final class PollenFeed {
    public static volatile boolean ENABLE_VOLTAGE_COMPENSATION = true;
    public static volatile boolean ENABLE_REV_COMPENSATION = true;
    public static volatile int REV_FEED_OFFSET_TPS = 100;
    public static volatile int REV_DELAY_MS = 100;
    public static volatile int REV_DURATION_MS = 500;

    private static final double INTAKE_POWER = 0.65;
    private static final int TRANSFER_PERCENT = 75;
    private final Intake intake;
    private final FlywheelShooter pollen;
    private final DoubleSupplier voltage;
    private boolean feeding;
    private long startNs;
    private long lastPowerNs;
    private boolean compensated;
    private double transferPower;
    private double volts;
    private double nominal;
    private RevFeedCompensation rev;

    public PollenFeed(HardwareMap hardware, Intake intake, FlywheelShooter pollen) {
        this(intake, pollen, () -> TransferPower.readVoltage(hardware));
    }

    PollenFeed(Intake intake, FlywheelShooter pollen, DoubleSupplier voltage) {
        intake.usePowerControl();
        this.intake = intake;
        this.pollen = pollen;
        this.voltage = voltage;
    }

    public boolean isFeeding() {
        return feeding;
    }

    /** Called on every feeding loop, including the first. A held trigger cannot rearm REV. */
    public double update(long nowNs, int pollenMask) {
        boolean starting = !feeding;
        if (starting) {
            feeding = true;
            startNs = nowNs;
            nominal = pollen.getSelectedTargetVelocity();
            if (ENABLE_REV_COMPENSATION && pollen instanceof VelocityPIDFShooter) {
                rev = new RevFeedCompensation(nominal, RevFeedCompensation.Mode.TIMED,
                        REV_FEED_OFFSET_TPS, REV_DELAY_MS, REV_DURATION_MS);
            }
        }

        boolean enableVoltage = ENABLE_VOLTAGE_COMPENSATION;
        if (starting || compensated != enableVoltage
                || (compensated && nowNs - lastPowerNs >= TransferPower.SAMPLE_PERIOD_NS)) {
            compensated = enableVoltage;
            lastPowerNs = nowNs;
            volts = compensated ? voltage.getAsDouble() : Double.NaN;
            transferPower = compensated ? TransferPower.compensated(TRANSFER_PERCENT, volts)
                    : TRANSFER_PERCENT / 100.0;
            intake.intake(INTAKE_POWER, transferPower);
        }

        // Disable immediately. Re-enable or change timing on the next burst only.
        if (!ENABLE_REV_COMPENSATION || nominal != pollen.getSelectedTargetVelocity()) rev = null;
        if (rev == null) return 0;
        double ms = (nowNs - startNs) / 1e6;
        return rev.update(ms, pollenMask, pollen.getCurrentVelocity(), true) - nominal;
    }

    /** The caller sets the next intake mode and resumes the nominal flywheel command. */
    public void end() {
        feeding = false;
        rev = null;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!feeding) {
            telemetry.addData("Feed compensation", "Voltage %s / REV %s",
                    ENABLE_VOLTAGE_COMPENSATION ? "on" : "off", ENABLE_REV_COMPENSATION ? "on" : "off");
            return;
        }
        telemetry.addData("Transfer", "%.1f%% %s", transferPower * 100,
                !compensated ? "fixed" : Double.isFinite(volts) ? "compensated" : "voltage unavailable");
        telemetry.addData("Pollen REV offset (ticks/s)", rev != null && rev.active() ? rev.offset : 0);
    }
}
