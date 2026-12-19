package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto RED AUDIENCE SOLO", group = "BioBuzz - A")
public class AutoRedAudienceSolo extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));
    private final Pose gardenPose = new Pose(BioBuzzDashboard.RED_GARDEN_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_GARDEN_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_GARDEN_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose shootingPoseAudience = new Pose(55, 16, Math.toRadians(180));
    private final Pose shootingAudienceGardenControlPose = new Pose(41, 9, Math.toRadians(180));

    private final double shootingServoPositionFlower = 0.05;

    private final Pose fieldCrossingPoseAudience = new Pose(24, 25, Math.toRadians(90));
    private final Pose fieldCrossingPoseScore = new Pose(24, 88, Math.toRadians(90));

    private final Pose flowerPreparePoseAudience = new Pose(22, 47.5, Math.toRadians(180));
    private final Pose flowerPoseAudience = new Pose(15, 47.5, Math.toRadians(180));

    private final Pose flowerPreparePoseScore = new Pose(47, 117, Math.toRadians(90));
    private final Pose flowerPoseScore = new Pose(47, 127.5, Math.toRadians(90));

    private final Pose parkControlPose = new Pose(32, 104, Math.toRadians(45));

    private final Pose parkPose = new Pose(BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startToShootingAudience, shootingAudienceToGarden, gardenToShootingAudience;

    //first tip successful path
    private PathChain gardenToShootingScore, flowerPrepareScoreToFlowerPrepareAudience;

    //first tip failed path
    private PathChain shootingAudienceToFlowerPrepareAudience;

    //common to both scenarios
    private PathChain flowerPrepareAudienceToShootingScore, shootingScoreToFlowerPrepareScore;
    private PathChain flowerPrepareScoreToFlowerScore, flowerScoreToFlowerPrepareScore;
    private PathChain flowerPrepareAudienceToFlowerAudience, flowerAudienceToFlowerPrepareAudience;

    private PathChain flowerPrepareScoreToPark;

    private boolean firstShootSuccessful = false;

    public AutoRedAudienceSolo() {
        super("RED AUDIENCE SOLO", BioBuzzDashboard.ALLIANCE_RED,
                Turret.RED_AUDIENCE_AUTO_SERVO_POSITION);
    }

    @Override
    protected Pose getStartPose() {
        return startPose;
    }

    @Override
    protected void onAutoStart() throws InterruptedException {
        warmUpShooter();
    }

    @Override
    protected void autonomousPathUpdate() {
        firstShoot();

        if(firstShootSuccessful)
            firstTipSuccessfulBranch();
        else
            firstTipFailedBranch();
    }

    public void firstShoot()
    {
        switch (pathState) {
            case 0:
                follower.followPath(startToShootingAudience, true); //grab garden
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(2);
                }
                break;
            case 2:
                if (shooters.isPollenFlyWheelReady() ||
                        pathTimer.getElapsedTime() >= AUTO_WARMUP_WAIT_TIME_MS) { //wait to have consistent speed

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();

                    setPathState(3);
                }
                break;

            case 3:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) //wait for 1 second to complete shooting
                {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    triggers.close();

                    follower.followPath(shootingAudienceToGarden, true); //grab garden

                    setPathState(4);
                }
                break;
            case 4:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(5);
                }
                break;
            case 5: //pickup pollens at garden
                //Use camera and check if hive tipped or not
                if(firstShootSuccessful)
                    pathState = 200;
                else
                    pathState = 100;
                break;
        }
    }

    public void firstTipFailedBranch() {
        switch (pathState) {
            case 100: //pickup pollens at garden & shoot at audience side
                if (pathTimer.getElapsedTime() > AUTO_GARDEN_WAIT_TIME_MS) {

                    follower.followPath(gardenToShootingAudience, true);

                    setPathState(101);
                }
                break;
            case 101: //
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(102);
                }
                break;
            case 102:
                intake.setIntakeMode(Intake.IntakeMode.FEED);
                triggers.open();
                pathTimer.resetTimer();
                setPathState(103);
                break;
            case 103: //shoot
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {

                    shooters.setShootingLocation(ShootingZone.NEAR);
                    intake.setIntakeMode(Intake.IntakeMode.OUT);
                    triggers.close();
                    follower.followPath(shootingAudienceToFlowerPrepareAudience, true);

                    setPathState(104);
                }
                break;
            case 104:
                if (!follower.isBusy()) {
                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(105);
                }
                break;
            case 105:
                if (pathTimer.getElapsedTime() > AUTO_WEDGE_DOWN_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareAudienceToFlowerAudience, true);
                    setPathState(106);
                }
                break;
            case 106:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(107);
                }
            case 107: //pickup at flower
                if (pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) {

                    follower.followPath(flowerAudienceToFlowerPrepareAudience, true);
                    setPathState(110);
                }
                break;
            case 110:
                if (!follower.isBusy()) {
                    wedge.up();
                    intake.setIntakeMode(Intake.IntakeMode.OUT);

                    turret.setServoPosition(shootingServoPositionFlower,shootingServoPositionFlower);

                    follower.followPath(flowerPrepareAudienceToShootingScore, true);

                    setPathState(111);
                }
                break;

            case 111:
                if (!follower.isBusy()) { //shoot
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();
                    setPathState(112);
                }
                break;
            case 112:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    follower.followPath(shootingScoreToFlowerPrepareScore, true);

                    setPathState(113);
                }
                break;
            case 113:
                if(!follower.isBusy())
                {
                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(114);
                }
                break;
            case 114:
                if(pathTimer.getElapsedTime() > AUTO_WEDGE_DOWN_WAIT_TIME_MS)
                {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareScoreToFlowerScore, true);

                    setPathState(120);
                }
                break;

            case 120: //arrived at the socre flower, shoot
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(121);
                }
                break;
            case 121: //pickup pollens, then shoot
                if(pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();
                    setPathState(122);
                }
                break;
            case 122: //shoot done, move out
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {
                    follower.followPath(flowerScoreToFlowerPrepareScore, true);
                    setPathState(123);
                }
                break;
            case 123: //moved out, reset robot, then park
                if(!follower.isBusy()) {
                    wedge.up();

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();
                    turret.resetTurretHeading();

                    follower.followPath(flowerPrepareScoreToPark, true);

                    setPathState(119);
                }
                break;

            case 199: //end of auto
                if (!follower.isBusy()) {
                    setPathState(-1);
                }
                break;
        }
    }

    public void firstTipSuccessfulBranch()
    {
        switch (pathState) {
            case 200: //pickup pollens at garden & move to score side shooting position
                if (pathTimer.getElapsedTime() > AUTO_GARDEN_WAIT_TIME_MS) {

                    follower.followPath(gardenToShootingScore, true);

                    setPathState(201);
                }
                break;
            case 201: //
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(202);
                }
                break;
            case 202:
                intake.setIntakeMode(Intake.IntakeMode.FEED);
                triggers.open();
                pathTimer.resetTimer();
                setPathState(203);
                break;

            case 203: //shoot
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    turret.setServoPosition(shootingServoPositionFlower,shootingServoPositionFlower);

                    //setPathState(-1);

                    follower.followPath(shootingScoreToFlowerPrepareScore, true);

                    setPathState(213);
                }
                break;
            case 213:
                if(!follower.isBusy())
                {
                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(214);
                }
                break;
            case 214:
                if(pathTimer.getElapsedTime() > AUTO_WEDGE_DOWN_WAIT_TIME_MS)
                {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareScoreToFlowerScore, true);

                    pathTimer.resetTimer();
                    setPathState(220);
                }
                break;

            case 220:
                if (!follower.isBusy()) {

                    pathTimer.resetTimer();
                    setPathState(221);
                }
                break;
            case 221:
                if(pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    setPathState(222);
                }
                break;
            case 222:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {
                    follower.followPath(flowerScoreToFlowerPrepareScore, true);
                    setPathState(223);
                }
                break;
            case 223:
                if(!follower.isBusy()) {
                    wedge.up();

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();
                    turret.resetTurretHeading();

                    follower.followPath(flowerPrepareScoreToPark, true);

                    setPathState(299);
                }
                break;

                //pickup audience side flower code (TBD)

            case 299: //end of auto
                if (!follower.isBusy()) {
                    setPathState(-1);
                }
                break;
        }
    }


    @Override
    public void buildPaths() {
        startToShootingAudience = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootingPoseAudience))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootingPoseAudience.getHeading())
                .build();

        shootingAudienceToGarden = follower.pathBuilder()
                .addPath(new BezierLine(shootingPoseAudience, shootingAudienceGardenControlPose))
                .setLinearHeadingInterpolation(shootingPoseAudience.getHeading(), shootingAudienceGardenControlPose.getHeading())
                .addPath(new BezierLine(shootingAudienceGardenControlPose, gardenPose))
                .setLinearHeadingInterpolation(shootingAudienceGardenControlPose.getHeading(), gardenPose.getHeading())
                .build();

        gardenToShootingAudience = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, shootingPoseAudience))
                .setLinearHeadingInterpolation(gardenPose.getHeading(), shootingPoseAudience.getHeading())
                .build();

        //first tip successful
        gardenToShootingScore = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, fieldCrossingPoseAudience))
                .setLinearHeadingInterpolation(gardenPose.getHeading(), fieldCrossingPoseAudience.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseAudience, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseAudience.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .addPath(new BezierLine(flowerPreparePoseScore, flowerPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), flowerPoseScore.getHeading())
                .build();


        flowerPrepareScoreToFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();

        //first tip failed
        shootingAudienceToFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(shootingPoseAudience, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(shootingPoseAudience.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();

        flowerPrepareAudienceToShootingScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseAudience, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseAudience.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .addPath(new BezierLine(flowerPreparePoseScore, flowerPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), flowerPoseScore.getHeading())
                .build();

        shootingScoreToFlowerPrepareScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(flowerPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();

        //common for flower pickip
        flowerPrepareAudienceToFlowerAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseAudience, flowerPoseAudience))
                .setLinearHeadingInterpolation(flowerPreparePoseAudience.getHeading(), flowerPoseAudience.getHeading())
                .build();

        flowerAudienceToFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseAudience, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(flowerPoseAudience.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();


        flowerPrepareScoreToFlowerScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, flowerPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), flowerPoseScore.getHeading())
                .build();

        flowerScoreToFlowerPrepareScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(flowerPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();


        flowerPrepareScoreToPark = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, parkControlPose))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), parkControlPose.getHeading())
                .addPath(new BezierLine(parkControlPose, parkPose))
                .setLinearHeadingInterpolation(parkControlPose.getHeading(), parkPose.getHeading())
                .build();
    }
}
