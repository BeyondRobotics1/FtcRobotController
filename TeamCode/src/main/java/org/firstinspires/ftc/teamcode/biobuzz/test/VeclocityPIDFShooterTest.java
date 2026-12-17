package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.opmode.ShootAutoCompleteState;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.BeamBreakers;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Wedge;

import java.util.List;

/** Shared test controls for a single BioBuzz velocity PIDF flywheel. */
public abstract class VeclocityPIDFShooterTest extends LinearOpMode {
    private static final long WARMUP_TIMEOUT_MS = 500;
    private static final long WARMUP_SAMPLE_INTERVAL_MS = 10;

    private final boolean testNectar;
    private Intake intake;
    private VelocityPIDFShooterGroup shooters;
    private TriggerGroup triggers;
    protected Wedge wedge;
    BeamBreakers beamBreaker;

    private boolean isIntakeOn;
    private Intake.IntakeMode selectedFeedMode;
    private ShootAutoCompleteState shootAutoCompleteMode = ShootAutoCompleteState.COMPLETED;

    protected VeclocityPIDFShooterTest(boolean testNectar) {
        this.testNectar = testNectar;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        selectedFeedMode = Intake.IntakeMode.FEED;
        shooters = new VelocityPIDFShooterGroup(hardwareMap, this);
        shooters.enablePollenShooter(!testNectar);
        shooters.enableNectarShooter(testNectar);
        VelocityPIDFShooter activeShooter = testNectar
                ? shooters.getNectarShooter() : shooters.getPollenShooter();
        String activeShooterName = testNectar ? "Nectar" : "Pollen";

        telemetry.addLine("Initializing intake");
        intake = new Intake(hardwareMap, this);

        telemetry.addLine("Initializing wedge");
        wedge = new Wedge(hardwareMap);
        wedge.up();

        telemetry.addLine("Initializing triggers");
        triggers = new TriggerGroup(hardwareMap);

        beamBreaker = new BeamBreakers(hardwareMap, this);

        telemetry.update();

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        PIDFCoefficients pidf = activeShooter.getPIDParameters();
        telemetry.addData("Active shooter", activeShooterName);
        telemetry.addData("Hub velocity PIDF", "P %.4f  I %.4f  D %.4f  F %.4f",
                pidf.p, pidf.i, pidf.d, pidf.f);
        telemetry.addLine("Right bumper: toggle intake");
        telemetry.addLine("Right trigger: reverse intake");
        telemetry.addLine("Left bumper: open " + activeShooterName + " trigger");
        telemetry.addLine("D-pad down: slow feed | left: medium feed | up: full feed");
        telemetry.addData("Feed mode", selectedFeedMode);
        telemetry.addLine("a: near location");
        telemetry.addLine("b: medium location");
        telemetry.addLine("y: far location");
        telemetry.addLine("x: far far location");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        try {
            warmUpShooter(hubs, activeShooter);

            while (opModeIsActive()) {
                hubs.forEach(LynxModule::clearBulkCache);

                intakeOp();
                shooters.doFlyWheelPID();

                if (gamepad1.xWasPressed())
                    shooters.setShootingLocation(ShootingZone.FAR_FAR);
                else if (gamepad1.yWasPressed())
                    shooters.setShootingLocation(ShootingZone.FAR);
                else if (gamepad1.bWasPressed())
                    shooters.setShootingLocation(ShootingZone.MEDIUM);
                else if (gamepad1.aWasPressed())
                    shooters.setShootingLocation(ShootingZone.NEAR);

                telemetry.addData("Active shooter", activeShooterName);
                telemetry.addData("Shooter location", activeShooter.getShooterPosition());
                telemetry.addData("Feed mode", selectedFeedMode);
                telemetry.addData("Flywheel current (A)", "%.2f", activeShooter.getCurrentAmps());
                telemetry.addData("Flywheel reported power", "%.2f", activeShooter.getAppliedPower());
                telemetry.addData("Nectar detected", beamBreaker.isNectarDetected());
                telemetry.update();
            }
        } finally {
            shooters.stop();
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
            triggers.close();
        }
    }

    private void intakeOp() {
        if (gamepad1.dpadDownWasPressed()) {
            selectedFeedMode = Intake.IntakeMode.SLOW_FEED;
        } else if (gamepad1.dpadLeftWasPressed()) {
            selectedFeedMode = Intake.IntakeMode.MEDIUM_FEED;
        } else if (gamepad1.dpadUpWasPressed()) {
            selectedFeedMode = Intake.IntakeMode.FEED;
        }

        if (gamepad1.rightBumperWasPressed()) {
            isIntakeOn = !isIntakeOn;
        }

        int count = beamBreaker.detect();

        if (Math.abs(gamepad1.right_trigger) > 0.5) {
            intake.setIntakeMode(Intake.IntakeMode.OUT);
        } else if (!isIntakeOn) {
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
        } else {
            if (shootAutoCompleteMode == ShootAutoCompleteState.COMPLETED) {
                //intake.setIntakeMode(Intake.IntakeMode.IN);
                if (count > 4) {
                    intake.setIntakeMode(Intake.IntakeMode.ALL_OUT);
                }
                else if (count == 4) {
                    intake.outtake(0.2,0);
                }
                else if (count == 3) {
                    intake.intake(0.9,0.7);
                }
                else if (count >= 1){
                    intake.intake(0.9,0.8);
                }
                else
                {
                    intake.intake(0.9,0.85);
                }
            } else {
                intake.setIntakeMode(selectedFeedMode);
            }
        }

        if (gamepad1.leftBumperWasPressed()) {
            shootAutoCompleteMode = ShootAutoCompleteState.START;
            if (testNectar) {
                triggers.openNectarTrigger();
            } else {
                triggers.openPollenTrigger();
            }
        } else if (gamepad1.leftBumperWasReleased()) {
            shootAutoCompleteMode = ShootAutoCompleteState.COMPLETED;
            triggers.close();
        }
    }

    private void warmUpShooter(List<LynxModule> hubs, VelocityPIDFShooter activeShooter) {
        ElapsedTime warmupTimer = new ElapsedTime();
        while (opModeIsActive() && warmupTimer.milliseconds() < WARMUP_TIMEOUT_MS) {
            hubs.forEach(LynxModule::clearBulkCache);
            shooters.doFlyWheelPID();

            if (activeShooter.getIsFlyWheelReady()) {
                telemetry.addData("Shooter warm-up", "Ready in %.0f ms", warmupTimer.milliseconds());
                telemetry.update();
                return;
            }

            sleep(WARMUP_SAMPLE_INTERVAL_MS);
        }

        if (opModeIsActive()) {
            telemetry.addData("Shooter warm-up", "Still settling after %.0f ms", warmupTimer.milliseconds());
            telemetry.update();
        }
    }
}
