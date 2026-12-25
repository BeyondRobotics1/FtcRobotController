package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.FlywheelShooterGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.PollenBeams;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.PollenFeed;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TriggerGroup;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.WarmupSequence;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Wedge;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

/** Shared autonomous lifecycle and hardware for the BioBuzz route OpModes. */
public abstract class BioBuzzAutoBase extends LinearOpMode {
    protected Follower follower;
    protected Intake intake;
    private TriggerGroup triggers;
    private PollenBeams pollenBeams;
    private PollenFeed feed;
    protected Wedge wedge;
    protected FlywheelShooterGroup<?> shooters;
    protected Turret turret;

    protected final Timer pathTimer = new Timer();
    protected int pathState;

    private final String selectedModeLabel;
    private final int alliance;
    private final double turretServoPosition;

    private boolean shooterRunning;
    private boolean twoStageWarmup;

    public static int AUTO_WARMUP_WAIT_TIME_MS = 3500;
    public static int AUTO_SHOOT_WAIT_TIME_MS = 1000;
    public static int AUTO_GARDEN_WAIT_TIME_MS = 1500;
    public static int AUTO_FLOWER_WAIT_TIME_MS = 1500;
    public static int AUTO_WEDGE_DOWN_WAIT_TIME_MS = 150;
    public static int AUTO_RED_SCORE_SIDE_WAIT_TIME_MS = 10000;
    public static int AUTO_RED_AUDIENCE_SIDE_WAIT_TIME_MS = 7000;
    public static int AUTO_BLUE_SCORE_SIDE_WAIT_TIME_MS = 10000;
    public static int AUTO_BLUE_AUDIENCE_SIDE_WAIT_TIME_MS = 10000;

    protected BioBuzzAutoBase(String modeName, int alliance, double turretServoPosition) {
        this.selectedModeLabel = "Auto " + modeName + " selected";
        this.alliance = alliance;
        this.turretServoPosition = turretServoPosition;
    }

    protected abstract Pose getStartPose();

    public abstract void buildPaths();

    protected abstract void autonomousPathUpdate();

    /** Optional setup after the match starts and before path timing begins. */
    protected void onAutoStart() throws InterruptedException {
    }

    @Override
    public final void runOpMode() throws InterruptedException {
        Pose startPose = getStartPose();
        initSubsystems(toPose2D(startPose));

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

        List<LynxModule> hubs = initBulkCaching();

        while (!isStarted() && !isStopRequested()) {
            follower.update();
            telemetry.addLine(selectedModeLabel);
            saveAndDisplayPose();
        }

        if (isStopRequested()) {
            return;
        }

        try {
            onAutoStart();

            pathTimer.resetTimer();
            setPathState(0);

            while (!isStopRequested() && opModeIsActive()) {
                hubs.forEach(LynxModule::clearBulkCache);
                follower.update();

                // Sample this loop's velocity before a path state decides whether to feed.
                if (shooterRunning) {
                    updateShooter(feed.isFeeding() ? feed.update(System.nanoTime(), pollenBeams.readMask()) : 0);
                }

                autonomousPathUpdate();
                saveAndDisplayPose();
            }
        } finally {
            try {
                if (shooterRunning) stopShooter();
            } finally {
                feed.end();
                intake.setIntakeMode(Intake.IntakeMode.IDLE);
                triggers.close();
            }
        }
    }

    protected final void setPathState(int newPathState) {
        pathState = newPathState;
    }

    private void updateShooter(double pollenOffset) {
        if (twoStageWarmup) {
            shooters.doTwoStageFlyWheelPID(WarmupSequence.AUTO_TRANSITION_PERCENT, pollenOffset);
        } else {
            shooters.doFlyWheelPID(pollenOffset);
        }
    }

    protected final void startFeed() {
        int mask = pollenBeams.readMask();
        double offset = feed.update(System.nanoTime(), mask);
        triggers.open();
        if (shooterRunning && offset > 0) updateShooter(offset);
    }

    protected final void endFeed(Intake.IntakeMode nextMode) {
        feed.end();
        intake.setIntakeMode(nextMode);
        triggers.close();
        if (shooterRunning && shooters.getPollenShooter().getTargetVelocity()
                != shooters.getPollenShooter().getSelectedTargetVelocity()) {
            updateShooter(0);
        }
    }

    protected final void startShooter(double power) {
        twoStageWarmup = false;
        shooters.setPower(power);
        shooterRunning = true;
    }

    protected final void stopShooter() {
        shooters.stop();
        shooterRunning = false;
    }

    protected final void warmUpShooter() {
        // Begin on the first active loop with fresh encoder readings.
        twoStageWarmup = true;
        shooterRunning = true;
    }

    private void initSubsystems(Pose2D startPose) {
        telemetry.addLine("Initializing shooters");
        shooters = FlywheelShooterGroup.create(hardwareMap, this);
        //for auto we only pollen shooter only
        //nectar shooter should be disabled to save battery
        shooters.enableNectarShooter(false);
        shooters.setShootingLocation(ShootingZone.AUTO);

        telemetry.addLine("Initializing intake");
        intake = new Intake(hardwareMap, this);
        pollenBeams = new PollenBeams(hardwareMap);
        feed = new PollenFeed(hardwareMap, intake, shooters.getPollenShooter());

        telemetry.addLine("Initializing triggers");
        triggers = new TriggerGroup(hardwareMap);
        triggers.close();

        telemetry.addLine("Initializing wedge");
        wedge = new Wedge(hardwareMap);
        wedge.up();

        telemetry.addLine("Initializing turret");

        turret = new Turret(hardwareMap, this, startPose, alliance, false, false);
        turret.setServoPosition(turretServoPosition, turretServoPosition);

        telemetry.update();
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

    private void saveAndDisplayPose() {
        feed.addTelemetry(telemetry);
        Pose pose = follower.getPose();
        telemetry.addData("X", pose.getX());
        telemetry.addData("Y", pose.getY());
        telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));
        BioBuzzDashboard.saveAutoEndPose(blackboard, toPose2D(pose));
        telemetry.update();
    }

    private static Pose2D toPose2D(Pose pose) {
        return new Pose2D(DistanceUnit.INCH, pose.getX(), pose.getY(),
                AngleUnit.DEGREES, Math.toDegrees(pose.getHeading()));
    }
}
