package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.FlywheelShooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.FlywheelShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.PollenBeams;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TransferPower;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Wedge;

import java.io.File;
import java.io.IOException;
import java.util.List;
import java.util.Locale;

/** Four-pollen comparison. The controller is locked at START. No changes to match settings. */
@Config
@TeleOp(name = "Shooter Recovery Test", group = "BioBuzz Test")
public class ShooterRecoveryTest extends LinearOpMode {
    public static volatile double DIP_THRESHOLD_TICKS_PER_SECOND = RecoveryMetrics.DEFAULT_DROP_TICKS_PER_SECOND;
    public static volatile boolean USE_INTAKE_ENCODER = false;
    public static volatile FeedSettings.Mode FEED_MODE = FeedSettings.Mode.POWER;
    public static volatile int INTAKE_POWER_PERCENT = 65;
    public static volatile int TRANSFER_POWER_PERCENT = 75;
    public static volatile int TRANSFER_TARGET_TPS = 1400;
    public static volatile int REV_FEED_OFFSET_TPS = 100;
    public static volatile int REV_DELAY_MS = 200;
    public static volatile int REV_DURATION_MS = 400;
    // Snapshot on Y. Never change the match gains or retune a moving flywheel.
    public static volatile double SOFTWARE_F = Shooter.kFPollen;
    private static final long ELECTRICAL_PERIOD_NS = TransferPower.SAMPLE_PERIOD_NS;
    private static final long TELEMETRY_PERIOD_NS = 100_000_000L;
    private static final int WARMUP_LIMIT_MS = 20000;
    private enum Control { REV, SOFTWARE, SOFTWARE_ASSIST }

    private Control control = Control.REV;
    private RevFeedCompensation.Mode revMode = RevFeedCompensation.Mode.BASELINE;
    private RevFeedCompensation selectedRev;
    private FlywheelShooter pollen;
    private Intake intake;
    private FeedSettings selectedFeed;
    private RecoveryFeeder feeder;
    private TriggerGroup triggers;
    private RecoveryTrial trial;
    private RecoveryLog log;
    private SoftwareWarmupLog warmup;
    private String warmupFile = "";
    private String status = "Stopped";
    private String fileName = "";
    private boolean running;
    private long spinStart;
    private long feedStart;
    private long nextElectrical;
    private long nextTelemetry;
    private double target;
    private double speed;
    private double volts;
    private double amps;
    private int beamMask;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intake = new Intake(hardwareMap, this);
        triggers = new TriggerGroup(hardwareMap);
        intake.setIntakeMode(Intake.IntakeMode.IDLE);
        feeder = new RecoveryFeeder(hardwareMap, intake);
        new Wedge(hardwareMap).up();
        PollenBeams beams = new PollenBeams(hardwareMap);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "pollenFlywheel");
        DcMotorEx nectar = hardwareMap.get(DcMotorEx.class, "nectarFlywheel");
        DcMotor.RunMode originalNectarMode = nectar.getMode();
        DcMotor.RunMode originalMode = motor.getMode();
        PIDFCoefficients originalGains = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        LynxModule.BulkCachingMode[] originalCaching = new LynxModule.BulkCachingMode[hubs.size()];
        for (int i = 0; i < hubs.size(); i++) originalCaching[i] = hubs.get(i).getBulkCachingMode();

        try {
            while (opModeInInit()) {
                if (gamepad1.aWasPressed()) control = Control.REV;
                if (gamepad1.bWasPressed()) control = Control.SOFTWARE;
                if (gamepad1.xWasPressed()) control = Control.SOFTWARE_ASSIST;
                telemetry.addLine("INIT only: A REV / B software / X software + recovery");
                telemetry.addData("Controller", control);
                selectFeedMode();
                displayFeedSettings();
                if (control != Control.REV) telemetry.addData("Next software F", SOFTWARE_F);
                telemetry.addLine("Y locks feed settings. MEDIUM pollen target. Load four pollens.");
                telemetry.addLine("START, then Y to spin. Hold LB when ready. B aborts.");
                if (control == Control.REV) telemetry.addLine("REV v2 after START: D-pad left baseline / up timed / right beam.");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;

            feeder.initialize();
            FlywheelShooterGroup<?> group = control == Control.REV
                    ? new VelocityPIDFShooterGroup(hardwareMap, null)
                    : new ShooterGroup(hardwareMap, null);
            group.enableNectarShooter(false);
            pollen = group.getPollenShooter();
            pollen.stop();
            pollen.setShootingLocation(ShootingZone.MEDIUM);
            target = pollen.getSelectedTargetVelocity();
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

            while (opModeIsActive()) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                speed = pollen.getCurrentVelocity();
                long now = System.nanoTime();
                beamMask = beams.readMask();
                update(now);
                if (now >= nextTelemetry) {
                    display();
                    nextTelemetry = now + TELEMETRY_PERIOD_NS;
                }
            }
        } finally {
            try {
                try {
                    stopOutputs();
                } finally {
                    feeder.restoreModes();
                }
                saveLogs("aborted");
            } finally {
                for (int i = 0; i < hubs.size(); i++) hubs.get(i).setBulkCachingMode(originalCaching[i]);
                if (pollen != null) {
                    nectar.setMode(originalNectarMode);
                    if (control == Control.REV) {
                        pollen.setPIDParameters(originalGains);
                    }
                    motor.setMode(originalMode);
                }
            }
        }
    }

    private void selectFeedMode() {
        if (gamepad1.dpadDownWasPressed() && !running) {
            FEED_MODE = FEED_MODE.next();
        }
    }

    private FeedSettings nextFeedSettings() {
        return new FeedSettings(FEED_MODE, INTAKE_POWER_PERCENT, TRANSFER_POWER_PERCENT,
                TRANSFER_TARGET_TPS, USE_INTAKE_ENCODER);
    }

    private void update(long now) {
        selectFeedMode();
        boolean spinPressed = gamepad1.yWasPressed();
        boolean feedPressed = gamepad1.leftBumperWasPressed();
        boolean baselinePressed = gamepad1.dpadLeftWasPressed();
        boolean compensatePressed = gamepad1.dpadRightWasPressed();
        boolean timedPressed = gamepad1.dpadUpWasPressed();
        if (gamepad1.b || !Double.isFinite(speed) || (running && trial != null && speed <= 0)) {
            stopOutputs();
            status = gamepad1.b ? "Aborted" : "Encoder lost - aborted";
            saveLogs("aborted");
            return;
        }
        if (!running) {
            if (control == Control.REV) {
                if (baselinePressed) revMode = RevFeedCompensation.Mode.BASELINE;
                if (compensatePressed) revMode = RevFeedCompensation.Mode.BEAM;
                if (timedPressed) revMode = RevFeedCompensation.Mode.TIMED;
            }
            if (gamepad1.right_bumper && !gamepad1.left_bumper && speed <= 30) {
                intake.setIntakeMode(beamMask == 15 ? Intake.IntakeMode.IDLE : Intake.IntakeMode.IN);
                return;
            }

            intake.setIntakeMode(Intake.IntakeMode.IDLE);
            if (!spinPressed || speed > 30 || gamepad1.left_bumper) return;
            FeedSettings nextFeed = nextFeedSettings();
            if (!nextFeed.valid()) {
                if (nextFeed.mode == FeedSettings.Mode.VOLTAGE_COMPENSATED) {
                    status = "Set intake 0-100% and transfer base " + FeedSettings.MIN_COMPENSATED_PERCENT
                            + "-" + FeedSettings.MAX_COMPENSATED_PERCENT + "%";
                } else {
                    status = nextFeed.mode == FeedSettings.Mode.VELOCITY
                            ? "Set intake 0-100% and transfer 1-" + FeedSettings.MAX_TRANSFER_TPS + " ticks/s"
                            : "Set intake and transfer to 0-100 percent";
                }
                return;
            }
            if (control == Control.REV) {
                selectedRev = new RevFeedCompensation(target, revMode, REV_FEED_OFFSET_TPS,
                        REV_DELAY_MS, REV_DURATION_MS);
                if (!selectedRev.valid()) {
                    status = "REV needs +1-100, duration 1-500 ms, window within 0-2000 ms";
                    return;
                }
            } else {
                double f = SOFTWARE_F;
                double maxSpeed = FlywheelShooter.DEFAULT_MAX_TICKS_PER_SECOND;
                if (!SoftwareWarmupLog.validFeedforward(f, target, maxSpeed)) {
                    status = "Invalid software F - check Dashboard";
                    return;
                }
                PIDFCoefficients gains = pollen.getPIDParameters();
                pollen.setPIDParameters(gains.p, gains.i, gains.d, f);
                warmup = new SoftwareWarmupLog(control.name(), target, maxSpeed, f);
                warmupFile = "";
                nextElectrical = now;
            }
            if (!feeder.prepare(nextFeed)) {
                status = "VELOCITY requires a transfer motor with encoder support";
                warmup = null;
                return;
            }
            selectedFeed = nextFeed;
            trial = null;
            fileName = "";
            running = true;
            spinStart = now;
        }

        if (trial == null) {
            double elapsedMs = (now - spinStart) / 1e6;
            if (warmup != null && elapsedMs >= 500 && speed <= 0) {
                stopOutputs();
                status = "No flywheel motion - check encoder and motor";
                saveLogs("no-motion");
                return;
            }
            pollen.doTwoStageFlyWheelPID(WarmupSequence.TELEOP_TRANSITION_PERCENT);
            boolean ready = pollen.getIsFlyWheelReady();
            if (warmup != null) {
                boolean sampleElectrical = now >= nextElectrical;
                if (sampleElectrical) {
                    volts = readVoltage();
                    amps = pollen.getCurrentAmps();
                    nextElectrical = now + ELECTRICAL_PERIOD_NS;
                }
                PIDFCoefficients active = pollen.getPIDParameters();
                warmup.record(elapsedMs, speed, pollen.getAppliedPower(), active.p, active.i, active.d,
                        sampleElectrical ? volts : Double.NaN, sampleElectrical ? amps : Double.NaN,
                        pollen.getReadyVelocitySpread(), ready);
            }
            status = ready ? "READY - hold LB to feed" : "Settling - release LB";
            if (elapsedMs >= WARMUP_LIMIT_MS) {
                stopOutputs();
                status = "Spin timeout - no feed";
                saveLogs("timeout");
                return;
            }
            if (!ready || !feedPressed || !gamepad1.left_bumper) return;
            if (selectedRev != null && selectedRev.offset > 0 && beamMask != 15) {
                status = "Compensation needs four occupied beams - B to stop";
                return;
            }
            double threshold = DIP_THRESHOLD_TICKS_PER_SECOND;
            if (!Double.isFinite(threshold) || threshold <= 0 || threshold >= target) {
                status = "Invalid dip threshold";
                return;
            }
            PIDFCoefficients gains = pollen.getPIDParameters();
            trial = new RecoveryTrial(target, threshold, control == Control.SOFTWARE_ASSIST);
            trial.rev = selectedRev;
            log = new RecoveryLog(control.name(), selectedFeed, target, threshold,
                    gains.p, gains.i, gains.d, gains.f);
            // Sample before opening the trigger so the first command uses a fresh voltage.
            volts = readVoltage();
            now = System.nanoTime();
            feedStart = now;
            nextElectrical = now;
            triggers.openPollenTrigger();
            feeder.start(volts);
        }

        double ms = (now - feedStart) / 1e6;
        boolean wasFeeding = trial.feeding();
        double feederVelocity = feeder.velocity();
        if (wasFeeding && feeder.feedbackLost(ms, feederVelocity)) {
            stopOutputs();
            status = "Transfer stopped - check encoder, direction and feed path";
            saveLogs("no-transfer-motion");
            return;
        }
        boolean electrical = now >= nextElectrical;
        if (electrical) {
            if (now != feedStart) volts = readVoltage();
            amps = pollen.getCurrentAmps();
            trial.burst.recordTransferCurrent(feeder.currentAmps(), wasFeeding);
            nextElectrical = now + ELECTRICAL_PERIOD_NS;
        }
        trial.burst.recordBeam1(ms, beamMask, speed);
        trial.sample(ms, gamepad1.left_bumper, speed,
                electrical ? volts : Double.NaN, electrical ? amps : Double.NaN, feederVelocity);
        if (selectedFeed.mode == FeedSettings.Mode.VELOCITY) {
            trial.burst.recordTransferVelocity(ms, feederVelocity, selectedFeed.targetTps, trial.feeding());
        }
        if (wasFeeding && !trial.feeding()) {
            stopFeed();
        } else if (trial.feeding() && electrical && selectedFeed.mode != FeedSettings.Mode.VELOCITY) {
            if (now != feedStart) feeder.updateVoltage(volts);
            trial.burst.recordTransferPower(feeder.commandedPower(), volts, selectedFeed.mode);
        }
        double requested = trial.rev == null ? target : trial.rev.update(ms, beamMask, speed, trial.feeding());
        if (requested > target) {
            pollen.setTargetVelocity(requested);
        } else if (trial.assisting) {
            ((Shooter) pollen).setRawPower(1.0);
        } else if (ms > 0) {
            // Stay on settling gains after a dip. Re-entering two-stage would restart spin-up.
            pollen.doFlyWheelPID();
        }
        // Hub velocity mode doesn't expose the internal PWM duty cycle.
        double softwarePower = control == Control.REV ? Double.NaN : pollen.getAppliedPower();
        double command = pollen.getTargetVelocity();
        if (trial.rev != null) trial.rev.peakRequested = Math.max(trial.rev.peakRequested, command);
        boolean ready = pollen.getIsFlyWheelReady();
        trial.burst.recordReadiness(ms, trial.feedEndMs, ready);
        log.record(ms, speed, beamMask, electrical ? volts : Double.NaN,
                electrical ? amps : Double.NaN, electrical ? trial.burst.transferAmps : Double.NaN,
                ready, trial, softwarePower, command);
        status = trial.feeding() ? "Feeding - release LB to stop" : "Recording recovery";
        if (trial.finished(ms)) {
            stopOutputs();
            status = "Complete";
            saveLogs("complete");
        }
    }

    private void stopFeed() {
        try {
            feeder.stop();
        } finally {
            triggers.closePollenTrigger();
        }
    }

    private void stopOutputs() {
        running = false;
        try {
            stopFeed();
        } finally {
            if (pollen != null) pollen.stop();
        }
    }

    private double readVoltage() {
        return TransferPower.readVoltage(hardwareMap);
    }

    private void saveLogs(String outcome) {
        if (warmup != null && warmupFile.isEmpty()) {
            try {
                warmupFile = warmup.save(AppUtil.ROBOT_DATA_DIR, outcome).getName();
            } catch (IOException | SecurityException ex) {
                warmupFile = "Save failed: " + ex.getMessage();
            }
        }
        if (log == null) return;
        try {
            File file = log.save(AppUtil.ROBOT_DATA_DIR, !"complete".equals(outcome));
            fileName = file.getName();
        } catch (IOException | SecurityException ex) {
            fileName = "Save failed: " + ex.getMessage();
        }
        log = null;
    }

    private void displayFeedSettings() {
        FeedSettings displayed = running ? selectedFeed : nextFeedSettings();
        if (!running) telemetry.addData("Next feed (D-pad down)", displayed.toString());
        if (selectedFeed != null) {
            telemetry.addData(running ? "Locked intake / transfer" : "Last intake / transfer", selectedFeed.toString());
        }
        telemetry.addData("Feeder encoder", displayed.encoder);
        if (trial != null && Double.isFinite(trial.burst.transferPowerPercent)) {
            BurstMetrics b = trial.burst;
            telemetry.addData("Transfer % (last / min / max)", "%.1f / %.1f / %.1f",
                    b.transferPowerPercent, b.minTransferPercent, b.maxTransferPercent);
            if (b.voltageFallback) telemetry.addLine("Voltage unavailable during feed - used base power");
        }
    }

    private void display() {
        telemetry.addData("Controller", control);
        displayFeedSettings();
        telemetry.addData("Trial", status);
        telemetry.addData("Target (ticks/s)", target);
        telemetry.addData("Velocity (ticks/s)", speed);
        telemetry.addData("Pollen beams occupied", "%d / 4", Integer.bitCount(beamMask));
        if (control == Control.REV) {
            if (!running) {
                telemetry.addLine("REV v2 D-pad left baseline / up timed / right beam");
                telemetry.addData("Next REV", "%s +%d ticks/s", revMode,
                        revMode == RevFeedCompensation.Mode.BASELINE ? 0 : REV_FEED_OFFSET_TPS);
                if (revMode == RevFeedCompensation.Mode.TIMED) {
                    telemetry.addData("Next delay / duration (ms)", "%d / %d", REV_DELAY_MS, REV_DURATION_MS);
                }
            } else {
                telemetry.addData("Selected REV", "%s +%d ticks/s", selectedRev.mode, selectedRev.offset);
                telemetry.addData("Requested (ticks/s)", pollen.getTargetVelocity());
            }
        }
        if (!running && control != Control.REV) telemetry.addData("Next software F", SOFTWARE_F);
        if (warmup != null && trial == null) {
            telemetry.addData("F / feedforward", "%.3f / %.1f%%", warmup.f, 100 * warmup.feedforward);
            telemetry.addData("Software power (%)", 100 * warmup.lastPower);
            telemetry.addData("Last error (ticks/s)", target - warmup.lastSpeed);
            telemetry.addData("Last / peak (ticks/s)", "%.0f / %.0f", warmup.lastSpeed, warmup.peakSpeed);
            telemetry.addData("Voltage (V)", volts);
            telemetry.addData("Current (A)", amps);
            telemetry.addData("First Strict ready (ms)", time(warmup.firstReadyMs));
        }
        if (!warmupFile.isEmpty()) telemetry.addData("Warm-up CSV", warmupFile);
        if (!running) {
            telemetry.addLine("RB load at rest. Y spin. B abort.");
        } else {
            telemetry.addLine("B abort. Feed requires a fresh LB press while ready.");
        }
        if (trial != null) {
            RecoveryMetrics m = trial.metrics;
            if (trial.rev != null) {
                RevFeedCompensation rev = trial.rev;
                telemetry.addData("REV command", "%s / %s / peak %.0f ticks/s", rev.mode,
                        rev.offset == 0 ? "baseline" : rev.peakRequested > target ? "SENT"
                                : running && trial.feeding() ? "waiting" : "NOT SENT", rev.peakRequested);
                telemetry.addData("REV offset / start / end", "+%d ticks/s, %s / %s ms",
                        rev.offset, time(rev.startMs), time(rev.endMs));
                telemetry.addData("All clear / speed / peak", "%s ms, %s / %s ticks/s",
                        time(rev.clearMs), time(rev.clearSpeed), time(rev.peakAfterClear));
            }
            if (running && Double.isFinite(volts)) telemetry.addData("Voltage (V)", volts);
            if (running && Double.isFinite(amps)) telemetry.addData("Shooter current (A)", amps);
            if (running && Double.isFinite(trial.burst.transferAmps)) {
                telemetry.addData("Transfer current (A)", trial.burst.transferAmps);
            }
            telemetry.addData("Estimated dips", "%d%s / 4", m.count, m.extraDip ? "+" : "");
            telemetry.addData("Minimum V / shooter peak A", "%.2f / %.2f", m.minVoltage, m.peakAmps);
            telemetry.addData("Transfer peak (A)", Double.isFinite(trial.burst.peakTransferAmps)
                    ? String.format(Locale.US, "%.2f", trial.burst.peakTransferAmps) : "Unavailable");
            displayBurst(trial.burst);
            if (trial.assistEnabled) {
                telemetry.addData("Assist / activations / timeouts", "%s / %d / %d",
                        trial.assisting, trial.assistCount, trial.assistTimeouts);
            }
            telemetry.addLine("Dip: pre > min ticks/s, spacing / 95% / 98% ms");
            for (int i = 0; i < m.count; i++) {
                RecoveryMetrics.Dip dip = m.dips[i];
                telemetry.addData("#" + (i + 1), "%.0f > %.0f, %s / %s / %s",
                        dip.preSpeed, dip.minimum, time(dip.intervalMs), time(dip.to95Ms), time(dip.to98Ms));
            }
            if (!running && (m.count != RecoveryMetrics.MAX_SHOTS || m.extraDip
                    || trial.burst.maxGapMs >= RecoveryMetrics.MIN_INTERVAL_MS)) {
                telemetry.addLine("Check CSV: count mismatch or long sample gap.");
            }
            if (!fileName.isEmpty()) telemetry.addData("CSV", fileName);
        }
        telemetry.update();
    }

    private void displayBurst(BurstMetrics b) {
        if (selectedFeed.mode == FeedSettings.Mode.VELOCITY) {
            telemetry.addData("Transfer target (ticks/s)", selectedFeed.targetTps);
            if (running && Double.isFinite(b.transferErrorTps)) {
                telemetry.addData("Transfer error (ticks/s)", b.transferErrorTps);
            }
            telemetry.addData("Transfer 90% (ms)", time(b.transfer90Ms));
        }
        if (running && Double.isFinite(b.feederTicksPerSecond)) {
            telemetry.addData("Feeder motor (ticks/s)", b.feederTicksPerSecond);
            telemetry.addData("Wheel (mm/s)", BurstMetrics.surfaceMmPerSecond(b.feederTicksPerSecond));
        }
        if (Double.isFinite(b.peakFeederTicksPerSecond)) {
            telemetry.addData(selectedFeed.encoder + " peak (ticks/s, mm/s)", "%.0f, %.0f",
                    b.peakFeederTicksPerSecond, BurstMetrics.surfaceMmPerSecond(b.peakFeederTicksPerSecond));
        } else {
            telemetry.addData("Feeder", "%s encoder - no motion detected", selectedFeed.encoder);
        }
        telemetry.addData("Burst start / min / loss (ticks/s)", "%.0f / %.0f / %.0f",
                b.startSpeed, b.minimum, b.speedLoss());
        telemetry.addData("Accumulated deficit (ticks)", "%.1f", b.deficitTicks);
        telemetry.addData("Feed duration (ms)", time(trial.feedEndMs));
        telemetry.addData("Beam 1 clear (ms, ticks/s)", "%s / %s",
                time(b.beam1ClearMs), time(b.beam1ClearSpeed));
        telemetry.addData("After feed 95% / 98% / Strict (ms)", "%s / %s / %s",
                time(b.postFeed95Ms), time(b.postFeed98Ms), time(b.postFeedReadyMs));
        telemetry.addData("Loop mean / max (ms)", "%.1f / %.1f", b.meanIntervalMs(), b.maxGapMs);
    }

    private static String time(double ms) {
        return Double.isNaN(ms) ? "-" : String.format(Locale.US, "%.0f", ms);
    }
}
