package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.util.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.BeamBreakers;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.PowerManager;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Wedge;

import java.util.List;

/**
 * Shared implementation for the red and blue BioBuzz driver-controlled OpModes.
 *
 * <p>The concrete OpModes only provide alliance-specific poses and labels so that
 * FTC can continue to expose separate RED and BLUE entries on the Driver Station.</p>
 */
public abstract class BioBuzzTeleOpBase extends LinearOpMode {
    protected enum StartingSide {
        AUDIENCE,
        SCORE
    }

    private DriveTrain driveTrain;
    private Intake intake;
    private VelocityPIDFShooterGroup shooters;
    private TriggerGroup triggers;
    private Turret turret;
    private PowerManager powerManager;
    private Wedge wedge;
    BeamBreakers beamBreaker;

    private Timer gameTimer;
    private Gamepad.RumbleEffect strongRumbleEffect;

    private boolean isAudienceSideTeleOp = true;
    private boolean isIntakeOn;
    private boolean isShooterOn;
    private boolean enableAutoAiming = true;
    private boolean enableAutoShootingSpeed = true;
    private boolean isHeadingToGoal;
    private int rumbleEndgame;

    int gamePieceCount = 0 ;
    boolean isNectarDetected = false;
    private Pose2D robotPose;
    private ShootAutoCompleteState shootAutoCompleteMode = ShootAutoCompleteState.COMPLETED;

    protected abstract int alliance();

    protected abstract String allianceName();

    protected abstract Pose2D audienceParkPose();

    protected abstract Pose2D scoreParkPose();

    protected abstract Pose2D imuResetPose();

    /**
     * Returns a fixed side for dedicated OpModes, or {@code null} when the
     * driver should choose the side during initialization.
     */
    protected StartingSide fixedStartingSide() {
        return null;
    }

    @Override
    public final void runOpMode() throws InterruptedException {
        initSubsystems();
        List<LynxModule> hubs = initBulkCaching();

        isIntakeOn = false;
        isShooterOn = true;

        prepareStartingSide();
        if (isStopRequested()) {
            return;
        }

        turret = new Turret(hardwareMap, this, robotPose, alliance(), false, false);
        turret.resetTurretHeading();

        gameTimer.resetTimer();
        warmUpShooter();
        isIntakeOn = true;

        boolean isInitialPinpointPositionSet = false;

        while (opModeIsActive() && !isStopRequested()) {

            if(!isInitialPinpointPositionSet)
            {
                turret.setIMUPoseToRobotStartPose();
                isInitialPinpointPositionSet = true;
            }

            hubs.forEach(LynxModule::clearBulkCache);

            //updatePowerManagement();

            telemetry.addLine(selectedModeLabel());
            telemetry.addLine("");

            driveTrain.setPower(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x);

            intakeOp();
            turretOp();
            shootOp();
            wedgeOp();
            doRumble();

            //powerManager.addTelemetry(telemetry);

            telemetry.update();
        }
    }

    private List<LynxModule> initBulkCaching() {
        telemetry.addLine("Initializing LynxModule");
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        telemetry.addLine("LynxModule initialized");
        telemetry.update();
        return hubs;
    }

    private void prepareStartingSide() {
        StartingSide fixedSide = fixedStartingSide();
        if (fixedSide != null) {
            isAudienceSideTeleOp = fixedSide == StartingSide.AUDIENCE;
            waitForStartWithFixedSide();
            return;
        }

        selectStartingSide();
    }

    private void waitForStartWithFixedSide() {
        while (!isStarted() && !isStopRequested()) {
            robotPose = BioBuzzDashboard.robotAutoEndPose(blackboard);
            telemetry.addLine(selectedModeLabel());

            robotPose = validAutoEndPoseOrDefault();

            addAutoEndPoseTelemetry();
            telemetry.update();
        }
    }

    private void selectStartingSide() {
        while (!isStarted() && !isStopRequested()) {
            robotPose = BioBuzzDashboard.robotAutoEndPose(blackboard);

            telemetry.addLine(selectedModeLabel());
            telemetry.addLine(selectedModeLabel());
            telemetry.addLine("");

            addAutoEndPoseTelemetry();
            telemetry.update();
        }
    }

    private void addAutoEndPoseTelemetry() {
        telemetry.addData("Auto end X (Inch):", robotPose.getX(DistanceUnit.INCH));
        telemetry.addData("Auto end Y (Inch):", robotPose.getY(DistanceUnit.INCH));
        telemetry.addData(
                "Auto end Heading (Degree):",
                robotPose.getHeading(AngleUnit.DEGREES));
    }

    private Pose2D validAutoEndPoseOrDefault() {
        if (robotPose != null && robotPose.getX(DistanceUnit.INCH) >= 5.0) {
            return robotPose;
        }
        return isAudienceSideTeleOp ? audienceParkPose() : scoreParkPose();
    }

    private String selectedModeLabel() {
        return "TeleOp " + allianceName() + " "
                + (isAudienceSideTeleOp ? "AUDIENCE" : "SCORE")
                + " selected";
    }

    private void warmUpShooter() throws InterruptedException {
        final int warmupSteps = 8;
        final double warmupPower = 0.8;//0.65
        for (int step = 1; step <= warmupSteps && !isStopRequested(); step++) {
            shooters.setPower(warmupPower * step / warmupSteps);
            sleep(25);
        }

        for (int i = 0; i < 30 && !isStopRequested(); i++) {
            shooters.doFlyWheelPID();
            sleep(10);
        }
    }

    private void intakeOp() {
        if (gamepad1.rightBumperWasPressed()) {
            isIntakeOn = !isIntakeOn;
        }

        gamePieceCount = beamBreaker.detect();
        isNectarDetected = beamBreaker.isNectarDetected();

        if (Math.abs(gamepad1.right_trigger) > 0.5) {
            intake.setIntakeMode(Intake.IntakeMode.OUT);
        } else if (!isIntakeOn) {
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
        } else if (shootAutoCompleteMode == ShootAutoCompleteState.COMPLETED) {
            //intake.setIntakeMode(Intake.IntakeMode.IN);
            if (gamePieceCount > 4) {
                intake.setIntakeMode(Intake.IntakeMode.ALL_OUT);
            }
            else if (gamePieceCount == 4) {
                intake.outtake(0.2,0);
            }
            else if (gamePieceCount == 3) {
                intake.intake(0.9,0.7);
            }
            else if (gamePieceCount >= 1){
                intake.intake(0.9,0.8);
            }
            else
            {
                intake.intake(0.9,0.85);
            }
        } else {
            intake.setIntakeMode(Intake.IntakeMode.FEED);
        }

        if (gamepad1.leftBumperWasPressed()) {
            shootAutoCompleteMode = ShootAutoCompleteState.START;
            triggers.open();
        } else if (gamepad1.leftBumperWasReleased()) {
            shootAutoCompleteMode = ShootAutoCompleteState.COMPLETED;
            triggers.close();
        }
    }

    private void turretOp() {
        isHeadingToGoal = turret.isHeadingToGoal();

        //reset IMU using gamepad2.left_bumper
        if (gamepad2.left_bumper) {
            turret.setIMUPose(imuResetPose());
        }

        //toggle auto aiming gamepad2.right_bumper
        if (gamepad2.rightBumperWasPressed()) {
            enableAutoAiming = !enableAutoAiming;
            if (!enableAutoAiming) {
                turret.resetTurretHeading();
            }
        }

        // Enable when turret auto-aiming is ready for driver use.
        turret.autoAim(enableAutoAiming);
    }

    private void shootOp() {
        if (gamepad2.dpadUpWasPressed()) {
            enableAutoShootingSpeed = true;
        }
        if (gamepad2.dpadDownWasPressed()) {
            enableAutoShootingSpeed = false;
        }

        // MEDIUM is currently the only enabled driver-controlled speed. Keeping
        // this decision here gives both alliances identical shooter behavior.
        if (!enableAutoShootingSpeed || gamePieceCount > 0) {

            if(!isNectarDetected)
                shooters.setNectarShootingLocation(ShootingZone.NOT_IN_SHOOTING_RANGE);
            else
                shooters.setNectarShootingLocation(turret.getNectarTurretZone());

            //shooters.setPollenShootingLocation(turret.getPollenTurretZone());
        }

        if (isShooterOn) {
            shooters.doFlyWheelPID();
        } else {
            shooters.stop();
        }
    }
    private void wedgeOp(){
        if(gamepad1.a){
            wedge.down();
        } else {
            wedge.up();
        }
  }

    private void doRumble() {
        if (gameTimer.getElapsedTimeSeconds() >= 80 && rumbleEndgame == 0) {
            rumbleEndgame = 1;
            gamepad1.runRumbleEffect(strongRumbleEffect);
            gamepad2.runRumbleEffect(strongRumbleEffect);
        }

        if (gameTimer.getElapsedTimeSeconds() >= 100 && rumbleEndgame == 1) {
            rumbleEndgame = 2;
            gamepad1.runRumbleEffect(strongRumbleEffect);
            gamepad2.runRumbleEffect(strongRumbleEffect);
        }
    }

    private void updatePowerManagement() {
        powerManager.update(
                driveTrain.getTotalCurrentAmps(),
                shooters.getTotalCurrentAmps());
        driveTrain.setPowerScale(powerManager.getDrivePowerScale());
    }

    private void initSubsystems() {
        telemetry.addLine("Initializing drive train");
        telemetry.update();
        driveTrain = new DriveTrain(hardwareMap, this, false);

        telemetry.addLine("Initializing shooters");
        telemetry.update();
        shooters = new VelocityPIDFShooterGroup(hardwareMap, this);
        shooters.setShootingLocation(ShootingZone.NOT_IN_SHOOTING_RANGE);
        //shooters.enablePollenShooter(false);

        telemetry.addLine("Initializing intake");
        telemetry.update();
        intake = new Intake(hardwareMap, this);

        telemetry.addLine("Initializing triggers");
        telemetry.update();
        triggers = new TriggerGroup(hardwareMap);

        telemetry.addLine("Initializing wedge");
        wedge = new Wedge(hardwareMap);
        wedge.up();

        telemetry.addLine("Initializing beam breaker");
        beamBreaker = new BeamBreakers(hardwareMap, this);


        powerManager = new PowerManager(hardwareMap);

        gameTimer = new Timer();
        strongRumbleEffect = new Gamepad.RumbleEffect.Builder()
                .addStep(0.5, 0.5, 100)
                .addStep(1, 1, 350)
                .addStep(0.5, 0.5, 100)
                .addStep(1, 1, 350)
                .addStep(0.5, 0.5, 100)
                .build();
    }
}
