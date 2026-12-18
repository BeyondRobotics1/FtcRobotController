package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.opmode.BioBuzzAutoBase;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence.Mode;

import java.util.EnumMap;
import java.util.List;
import java.util.function.Function;

@Config
@TeleOp(name = "ShooterWarmupTest", group = "BioBuzz Test")
public class ShooterWarmupTest extends LinearOpMode {
    // Snapshot these Dashboard values once per trial so a run never mixes gains.
    public static volatile double kP = 10;
    public static volatile double kI = 4;
    public static volatile double kD = 10;
    public static volatile double kF = 17;
    public static volatile double ACCEL_P = 10;
    public static volatile double ACCEL_I = 0;
    public static volatile double ACCEL_D = 0;
    public static volatile double ACCEL_F = 25;
    public static volatile double TRANSITION_PERCENT = WarmupSequence.TELEOP_TRANSITION_PERCENT;

    private static final double BOOST_TARGET_MULTIPLIER = 1.25;
    private static final double STOPPED_THRESHOLD_TICKS_PER_SECOND = 30.0;

    private Mode selectedMode = Mode.DIRECT;
    private final EnumMap<Mode, WarmupMetrics> results = new EnumMap<>(Mode.class);

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        // Supply the comparison telemetry here instead of duplicating the shooter's readout.
        VelocityPIDFShooterGroup shooters = new VelocityPIDFShooterGroup(hardwareMap, null);
        shooters.enableNectarShooter(false);
        shooters.setShootingLocation(ShootingZone.MEDIUM);
        VelocityPIDFShooter pollen = shooters.getPollenShooter();
        PIDFCoefficients originalGains = pollen.getPIDParameters();
        PIDFCoefficients appliedGains = originalGains;
        PIDFCoefficients settlingGains = originalGains;
        PIDFCoefficients accelerationGains = null;
        double transitionPercent = 0;
        double shotTarget = pollen.getSelectedTargetVelocity();
        double boostTarget = Math.min(shotTarget * BOOST_TARGET_MULTIPLIER,
                VelocityPIDFShooter.DEFAULT_MAX_TICKS_PER_SECOND);
        Intake intake = new Intake(hardwareMap, this);
        TriggerGroup triggers = new TriggerGroup(hardwareMap);

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        while (opModeInInit()) {
            readModeSelection();
            telemetry.addLine("Gamepad 1   A Direct | B Boost | X Two-stage");
            telemetry.addLine("START begins the first trial. A/B/X stops and restarts with Dashboard edits.");
            telemetry.addData("Settling P / I / D / F", "%.3f / %.3f / %.3f / %.3f", kP, kI, kD, kF);
            telemetry.addData("X acceleration P / I / D / F", "%.3f / %.3f / %.3f / %.3f",
                    ACCEL_P, ACCEL_I, ACCEL_D, ACCEL_F);
            telemetry.addData("X transition", "%.1f%% of %.0f ticks/s or %d ms",
                    TRANSITION_PERCENT, shotTarget, WarmupSequence.TWO_STAGE_TIMEOUT_MS);
            telemetry.addLine("150 ms tolerance / spread: Strict 40/30, Medium 40/60, Relaxed 60/80");
            telemetry.addData("Slope", "%d ms, +/-%.0f, spread <= %.0f, |slope| <= %.0f ticks/s²",
                    WarmupMetrics.SLOPE_WINDOW_MS, WarmupMetrics.SLOPE_TOLERANCE,
                    WarmupMetrics.SLOPE_MAX_SPREAD, WarmupMetrics.SLOPE_MAX_TICKS_PER_SECOND_SQUARED);
            telemetry.addLine("Hold left bumper to allow one feed per trial. Release to stop feeding.");
            telemetry.addLine("Leave the bumper released for 10 s and at least 1 s after Strict.");
            telemetry.addLine("A feed freezes the unloaded measurements. * means a partial window.");
            telemetry.addData("Warm-up mode", selectedMode);
            telemetry.addData("Feed on Strict or timeout (ms)", BioBuzzAutoBase.AUTO_WARMUP_WAIT_TIME_MS);
            telemetry.update();
            idle();
        }

        ElapsedTime sinceTrialStart = new ElapsedTime();
        WarmupSequence sequence = null;
        WarmupMetrics trial = null;
        double firstFeedMs = -1;
        String firstFeedReason = "Pending";
        boolean feeding = false;

        try {
            while (opModeIsActive()) {
                hubs.forEach(LynxModule::clearBulkCache);

                if (readModeSelection()) {
                    shooters.stop();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.closePollenTrigger();
                    if (appliedGains != settlingGains) {
                        pollen.setPIDParameters(settlingGains);
                        appliedGains = settlingGains;
                    }
                    trial = null;
                    sequence = null;
                    firstFeedMs = -1;
                    firstFeedReason = "Pending";
                    feeding = false;
                }

                double measuredVelocity = pollen.getCurrentVelocity();
                if (trial == null && measuredVelocity <= STOPPED_THRESHOLD_TICKS_PER_SECOND) {
                    PIDFCoefficients requested = new PIDFCoefficients(kP, kI, kD, kF);
                    PIDFCoefficients accel = new PIDFCoefficients(ACCEL_P, ACCEL_I, ACCEL_D, ACCEL_F);
                    double percent = TRANSITION_PERCENT;
                    if (!validGains(requested) || (selectedMode == Mode.TWO_STAGE
                            && (!validGains(accel) || !(percent > 0 && percent <= 100)))) {
                        telemetry.addLine("Stopped. Use finite nonnegative gains and a transition above 0% up to 100%.");
                        telemetry.update();
                        idle();
                        continue;
                    }
                    // A temporary acceleration stage must not erase the baseline comparisons.
                    if (!sameGains(settlingGains, requested)) {
                        results.clear();
                    } else if (accelerationGains != null && (!sameGains(accelerationGains, accel)
                            || transitionPercent != percent)) {
                        results.remove(Mode.TWO_STAGE);
                    }
                    settlingGains = requested;
                    accelerationGains = accel;
                    transitionPercent = percent;
                    sequence = new WarmupSequence(selectedMode, shotTarget, transitionPercent);
                    PIDFCoefficients initialGains = selectedMode == Mode.TWO_STAGE
                            ? accelerationGains : settlingGains;
                    if (!sameGains(appliedGains, initialGains)) {
                        pollen.setPIDParameters(initialGains);
                    }
                    appliedGains = initialGains;
                    trial = new WarmupMetrics(shotTarget);
                    results.put(selectedMode, trial);
                    sinceTrialStart.reset();
                    if (sequence.inInitialStage()) {
                        pollen.setTargetVelocity(selectedMode == Mode.BOOST ? boostTarget : shotTarget);
                    }
                }

                long elapsedNanos = sinceTrialStart.nanoseconds();
                double elapsedMs = elapsedNanos / 1_000_000.0;
                if (sequence != null && sequence.handoff(elapsedMs, measuredVelocity)
                        && selectedMode == Mode.TWO_STAGE) {
                    pollen.setPIDParameters(settlingGains);
                    appliedGains = settlingGains;
                }

                // The Hub holds the initial velocity command until the one-way handoff.
                boolean initialStage = sequence != null && sequence.inInitialStage();
                if (trial != null && !initialStage) {
                    shooters.doFlyWheelPID();
                }

                if (trial != null) {
                    trial.record(elapsedNanos, measuredVelocity, initialStage);
                }
                boolean ready = trial != null && !initialStage && trial.strictReady();

                if (trial != null && !initialStage && firstFeedMs < 0 && gamepad1.left_bumper
                        && (ready || elapsedMs >= BioBuzzAutoBase.AUTO_WARMUP_WAIT_TIME_MS)) {
                    trial.onFeed();
                    firstFeedMs = sinceTrialStart.milliseconds();
                    firstFeedReason = ready ? "Ready" : "Timeout";
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.openPollenTrigger();
                    feeding = true;
                } else if (feeding && (!gamepad1.left_bumper
                        || elapsedMs - firstFeedMs >= BioBuzzAutoBase.AUTO_SHOOT_WAIT_TIME_MS)) {
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.closePollenTrigger();
                    feeding = false;
                }

                telemetry.addData("Mode / phase", "%s / %s", selectedMode,
                        trial == null ? "Waiting for wheel to stop"
                                : trial.fed ? "Measurements frozen"
                                : initialStage ? (selectedMode == Mode.BOOST ? "Boosting" : "Accelerating")
                                : ready ? "Strict ready" : "Settling");
                telemetry.addData("Applied P / I / D / F", "%.3f / %.3f / %.3f / %.3f",
                        appliedGains.p, appliedGains.i, appliedGains.d, appliedGains.f);
                if (sequence != null && selectedMode == Mode.TWO_STAGE) {
                    telemetry.addData("X handoff threshold", "%.1f%% (%.1f ticks/s)",
                            transitionPercent, sequence.handoffVelocity);
                    telemetry.addData("X handoff (ms / ticks/s)", initialStage ? "Pending"
                            : Math.round(sequence.getHandoffMs()) + " / " + Math.round(sequence.getMeasuredAtHandoff()));
                    telemetry.addData("X handoff reason", initialStage ? "Pending"
                            : sequence.timedOut() ? "Timeout" : "Velocity");
                }
                if (trial != null && (kP != settlingGains.p || kI != settlingGains.i
                        || kD != settlingGains.d || kF != settlingGains.f
                        || ACCEL_P != accelerationGains.p || ACCEL_I != accelerationGains.i
                        || ACCEL_D != accelerationGains.d || ACCEL_F != accelerationGains.f
                        || TRANSITION_PERCENT != transitionPercent)) {
                    telemetry.addLine("Dashboard edits pending. Press A, B or X for a new trial.");
                }
                addComparison(trial);
                if (trial != null) {
                    telemetry.addData("Ready now S / M / R", "%b / %b / %b",
                            trial.strictReady(), trial.mediumReady(), trial.relaxedReady());
                    telemetry.addData("Slope ready now", trial.slopeReady());
                    if (Double.isFinite(trial.velocitySlope())) {
                        telemetry.addData("Velocity slope (ticks/s²)", trial.velocitySlope());
                    } else {
                        telemetry.addData("Velocity slope (ticks/s²)", "Waiting for in-band samples");
                    }
                }
                telemetry.addData("Shot target (ticks/s)", shotTarget);
                telemetry.addData("Requested (ticks/s)", pollen.getTargetVelocity());
                telemetry.addData("Measured (ticks/s)", measuredVelocity);
                if (trial != null) {
                    telemetry.addData("Strict spread / limit (ticks/s)", "%.0f / %.0f",
                            trial.strictSpread(), WarmupMetrics.STRICT_MAX_SPREAD);
                }
                telemetry.addData("First feed (ms) / reason", "%s / %s",
                        displayTime(firstFeedMs), firstFeedReason);
                telemetry.update();
            }
        } finally {
            try {
                shooters.stop();
                intake.setIntakeMode(Intake.IntakeMode.IDLE);
                triggers.closePollenTrigger();
            } finally {
                if (appliedGains != originalGains) {
                    pollen.setPIDParameters(originalGains);
                }
            }
        }
    }

    private void addComparison(WarmupMetrics trial) {
        telemetry.addLine("DIRECT (A) / BOOST (B) / TWO_STAGE (X)    * partial");
        compare("90% target (ms)", m -> milestone(m, m.ninetyPercentMs, m == trial));
        compare("First target (ms)", m -> milestone(m, m.firstTargetMs, m == trial));
        compare("Warm-up peak over target (ticks/s)", ShooterWarmupTest::overshoot);
        compare("10 s peak over target (ticks/s)", ShooterWarmupTest::tenSecondPeak);
        compare("Strict ready (ms)", m -> stableTime(m, m.strictReadyMs, m == trial));
        compare("Medium ready (ms)", m -> stableTime(m, m.mediumReadyMs, m == trial));
        compare("Relaxed ready (ms)", m -> stableTime(m, m.relaxedReadyMs, m == trial));
        compare("Slope ready (ms)", m -> stableTime(m, m.slopeReadyMs, m == trial));
        compare("1 s min-max (ticks/s)", ShooterWarmupTest::velocityRange);
        compare("1 s Strict ready (%)", ShooterWarmupTest::readyPercent);
        compare("Strict losses 1 s (total)", ShooterWarmupTest::losses);
    }

    private void compare(String label, Function<WarmupMetrics, String> format) {
        telemetry.addData(label, "%s / %s / %s", result(Mode.DIRECT, format),
                result(Mode.BOOST, format), result(Mode.TWO_STAGE, format));
    }

    private String result(Mode mode, Function<WarmupMetrics, String> format) {
        WarmupMetrics metrics = results.get(mode);
        return metrics == null ? "-" : format.apply(metrics);
    }

    private static String milestone(WarmupMetrics metrics, double timeMs, boolean active) {
        return timeMs < 0 && (!active || metrics.fed) ? "Not reached" : displayTime(timeMs);
    }

    private static String overshoot(WarmupMetrics metrics) {
        return metrics == null ? "-" : Long.toString(Math.round(metrics.peakOvershootTicksPerSecond));
    }

    private static String tenSecondPeak(WarmupMetrics metrics) {
        if (metrics == null) return "-";
        return Math.round(metrics.tenSecondPeakTicksPerSecond) + (metrics.peakComplete() ? "" : "*");
    }

    private static String velocityRange(WarmupMetrics metrics) {
        if (metrics == null || metrics.strictReadyMs < 0) return "-";
        return Math.round(metrics.postStrictMinVelocity) + "-" + Math.round(metrics.postStrictMaxVelocity)
                + (metrics.postStrictComplete() ? "" : "*");
    }

    private static String readyPercent(WarmupMetrics metrics) {
        if (metrics == null || !Double.isFinite(metrics.postStrictReadyPercent())) return "-";
        return String.format("%.1f%s", metrics.postStrictReadyPercent(), metrics.postStrictComplete() ? "" : "*");
    }

    private static String losses(WarmupMetrics metrics) {
        if (metrics == null || metrics.strictReadyMs < 0) return "-";
        return metrics.firstSecondLosses + (metrics.postStrictComplete() ? "" : "*")
                + " (" + metrics.totalLosses + ")";
    }

    private static String stableTime(WarmupMetrics metrics, double timeMs, boolean active) {
        if (timeMs >= 0) return displayTime(timeMs);
        if (metrics.fed) return metrics.feedBeforeReady ? "Timeout feed" : "Fed";
        return active ? "Pending" : "Not reached";
    }

    private static boolean validGain(double gain) {
        return Double.isFinite(gain) && gain >= 0;
    }

    private static boolean validGains(PIDFCoefficients gains) {
        return validGain(gains.p) && validGain(gains.i) && validGain(gains.d) && validGain(gains.f);
    }

    private static boolean sameGains(PIDFCoefficients a, PIDFCoefficients b) {
        return a.p == b.p && a.i == b.i && a.d == b.d && a.f == b.f;
    }

    private boolean readModeSelection() {
        if (gamepad1.aWasPressed()) {
            selectedMode = Mode.DIRECT;
            return true;
        }
        if (gamepad1.bWasPressed()) {
            selectedMode = Mode.BOOST;
            return true;
        }
        if (gamepad1.xWasPressed()) {
            selectedMode = Mode.TWO_STAGE;
            return true;
        }
        return false;
    }

    private static String displayTime(double milliseconds) {
        return milliseconds < 0 ? "Pending" : Long.toString(Math.round(milliseconds));
    }
}
