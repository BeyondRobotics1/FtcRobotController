package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.opmode.BioBuzzAutoBase;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooterGroup;

import java.util.List;

@TeleOp(name = "ShooterWarmupTest", group = "BioBuzz Test")
public class ShooterWarmupTest extends LinearOpMode {
    private static final double BOOST_TARGET_MULTIPLIER = 1.25;
    private static final long BOOST_MAX_DURATION_MS = 200;
    private static final double BOOST_HANDOFF_MARGIN_TICKS_PER_SECOND = 150.0;
    private static final double STOPPED_THRESHOLD_TICKS_PER_SECOND = 30.0;

    private enum WarmupMode {
        DIRECT,
        BOOST
    }

    private WarmupMode selectedMode = WarmupMode.DIRECT;

    @Override
    public void runOpMode() {
        VelocityPIDFShooterGroup shooters = new VelocityPIDFShooterGroup(hardwareMap, this);
        shooters.enableNectarShooter(false);
        shooters.setShootingLocation(ShootingZone.MEDIUM);
        VelocityPIDFShooter pollen = shooters.getPollenShooter();
        double shotTarget = Shooter.kTargetSpeedMediumPollen * VelocityPIDFShooter.DEFAULT_MAX_TICKS_PER_SECOND;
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
            telemetry.addLine("Gamepad 1 A: Direct | B: Boost. START begins the first trial.");
            telemetry.addLine("During the test, A or B stops the wheel and queues another trial.");
            telemetry.addLine("Hold left bumper to allow one feed per trial. Release to stop feeding.");
            telemetry.addData("Warm-up mode", selectedMode);
            telemetry.addData("Feed timeout from trial start (ms)", BioBuzzAutoBase.AUTO_WARMUP_WAIT_TIME_MS);
            telemetry.update();
            idle();
        }

        ElapsedTime sinceTrialStart = new ElapsedTime();
        double directReadyMs = -1;
        double boostReadyMs = -1;
        double firstReadyMs = -1;
        double firstFeedMs = -1;
        String firstFeedReason = "Pending";
        boolean trialRunning = false;
        boolean boosting = false;
        boolean feeding = false;

        try {
            while (opModeIsActive()) {
                hubs.forEach(LynxModule::clearBulkCache);

                if (readModeSelection()) {
                    shooters.stop();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.closePollenTrigger();
                    firstReadyMs = -1;
                    firstFeedMs = -1;
                    firstFeedReason = "Pending";
                    trialRunning = false;
                    boosting = false;
                    feeding = false;
                }

                double measuredVelocity = pollen.getCurrentVelocity();
                if (!trialRunning && measuredVelocity <= STOPPED_THRESHOLD_TICKS_PER_SECOND) {
                    sinceTrialStart.reset();
                    trialRunning = true;
                    boosting = selectedMode == WarmupMode.BOOST;
                    if (boosting) {
                        pollen.setTargetVelocity(boostTarget);
                    }
                }

                double elapsedMs = sinceTrialStart.milliseconds();
                if (boosting && (elapsedMs >= BOOST_MAX_DURATION_MS
                        || measuredVelocity >= shotTarget - BOOST_HANDOFF_MARGIN_TICKS_PER_SECOND)) {
                    boosting = false;
                }

                // The Hub holds the boost target. The normal update would replace it with MEDIUM.
                if (trialRunning && !boosting) {
                    shooters.doFlyWheelPID();
                }

                boolean ready = trialRunning && !boosting && shooters.isPollenFlyWheelReady();
                if (ready && firstReadyMs < 0) {
                    firstReadyMs = sinceTrialStart.milliseconds();
                    if (selectedMode == WarmupMode.DIRECT) {
                        directReadyMs = firstReadyMs;
                    } else {
                        boostReadyMs = firstReadyMs;
                    }
                }

                if (trialRunning && !boosting && firstFeedMs < 0 && gamepad1.left_bumper
                        && (ready || elapsedMs >= BioBuzzAutoBase.AUTO_WARMUP_WAIT_TIME_MS)) {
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

                telemetry.addData("Warm-up mode", selectedMode);
                telemetry.addData("Trial phase", !trialRunning ? "Waiting for wheel to stop"
                        : boosting ? "Boosting" : ready ? "Ready" : "Settling at shot target");
                telemetry.addData("Requested / measured (ticks/s)", "%.0f / %.0f",
                        pollen.getTargetVelocity(), measuredVelocity);
                telemetry.addData("Last direct time to ready (ms)", displayTime(directReadyMs));
                telemetry.addData("Last boost time to ready (ms)", displayTime(boostReadyMs));
                telemetry.addData("Trial time to ready (ms)", displayTime(firstReadyMs));
                telemetry.addData("Trial time to first feed (ms)", displayTime(firstFeedMs));
                telemetry.addData("First feed reason", firstFeedReason);
                telemetry.update();
            }
        } finally {
            shooters.stop();
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
            triggers.closePollenTrigger();
        }
    }

    private boolean readModeSelection() {
        if (gamepad1.aWasPressed()) {
            selectedMode = WarmupMode.DIRECT;
            return true;
        }
        if (gamepad1.bWasPressed()) {
            selectedMode = WarmupMode.BOOST;
            return true;
        }
        return false;
    }

    private static String displayTime(double milliseconds) {
        return milliseconds < 0 ? "Pending" : Long.toString(Math.round(milliseconds));
    }
}
