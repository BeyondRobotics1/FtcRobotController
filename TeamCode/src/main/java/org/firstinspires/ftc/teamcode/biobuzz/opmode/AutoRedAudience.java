package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto RED AUDIENCE", group = "BioBuzz")
public class AutoRedAudience extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));
    private final Pose gardenPose = new Pose(BioBuzzDashboard.RED_GARDEN_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_GARDEN_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_GARDEN_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose scorePose = new Pose(54, 7.125, Math.toRadians(180));

    private final Pose fieldCrossingPoseAudience = new Pose(24, 25, Math.toRadians(90));
    private final Pose fieldCrossingPoseScore = new Pose(24, 94, Math.toRadians(90));

    private final Pose flowerPreparePoseScore = new Pose(49, 118, Math.toRadians(90));
    private final Pose flowerPoseScore = new Pose(49, 127, Math.toRadians(90));

    private final Pose flowerPreparePoseAudience = new Pose(22, 50, Math.toRadians(180));
    private final Pose flowerPoseAudience = new Pose(15, 49, Math.toRadians(180));

    private final Pose controlScoreToParkPose = new Pose(36, 30, Math.toRadians(90));

    private final Pose parkPose = new Pose(BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_AUDIENCE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startScore, scoreGarden, gardenScore;

    //first tip successful path
    private PathChain gardenFlowerPrepareScore, flowerPrepareScoreFlowerPrepareAudience;

    //first tip failed path
    private PathChain scoreFlowerPrepareAudience;

    //common to both scenarios
    private PathChain flowerPrepareAudienceFlowerPrepareScore;
    private PathChain flowerPrepareFlowerScore, flowerFlowerPrepareScore;
    private PathChain flowerPrepareFlowerAudience, flowerFlowerPrepareAudience;

    private PathChain flowerPrepareScorePark;

    private boolean firstShootSuccessful = false;

    public AutoRedAudience() {
        super("RED AUDIENCE", BioBuzzDashboard.ALLIANCE_RED,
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
                follower.followPath(startScore, true); //grab garden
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
                        pathTimer.getElapsedTime() > AUTO_WARMUP_WAIT_TIME_MS) { //wait to have consistent speed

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

                    follower.followPath(scoreGarden, true); //grab garden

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
                if (pathTimer.getElapsedTime() > AUTO_GARDEN_WAIT_TIME_MS) {

                    follower.followPath(gardenScore, true);

                    setPathState(6);
                }
                break;

            case 6: //pickup pollens at garden
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(7);
                }
                break;
            case 7: //pickup pollens at garden
                //if (!follower.isBusy()) {
                //    pathTimer.resetTimer();
                //   setPathState(7);
               // }
                if(firstShootSuccessful)
                    pathState = 200;
                else
                    pathState = 100;
                break;
            default:
                break;
        }
    }

    public void firstTipFailedBranch() {
        switch (pathState) {
            case 100:
                intake.setIntakeMode(Intake.IntakeMode.FEED);
                triggers.open();
                pathTimer.resetTimer();
                setPathState(101);
                break;
            case 101: //shoot
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.OUT);
                    triggers.close();
                    follower.followPath(scoreFlowerPrepareAudience, true);

                    setPathState(102);
                }
                break;
            case 102:
                if (!follower.isBusy()) {
                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(103);
                }
                break;
            case 103:
                if (pathTimer.getElapsedTime() > 50) {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareFlowerAudience, true);
                    setPathState(104);
                }
                break;
            case 104:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(105);
                }
            case 105:
                if (pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) {

                    follower.followPath(flowerFlowerPrepareAudience, true);
                    setPathState(110);
                }
                break;
            case 110:
                if (!follower.isBusy()) {
                    wedge.up();
                    intake.setIntakeMode(Intake.IntakeMode.OUT);

                    turret.setServoPosition(0.05,0.05);

                    follower.followPath(flowerPrepareAudienceFlowerPrepareScore, true);
                    setPathState(111);
                }
                break;

            case 111:
                if (!follower.isBusy()) {
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();
                    setPathState(112);
                }
                break;
            case 112: //shoot
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(113);
                }
                break;
            case 113:
                if(pathTimer.getElapsedTime() > 50)
                {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareFlowerScore, true);

                    setPathState(120);
                }
                break;

            case 120:
                if (!follower.isBusy()) {

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();

                    pathTimer.resetTimer();
                    setPathState(121);
                }
                break;
            case 121:
                if(pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS + 1000) {

                    follower.followPath(flowerFlowerPrepareScore, true);
                    setPathState(122);
                }
                break;
            case 122:
                if(!follower.isBusy()) {
                    wedge.up();

                    setPathState(123);
                }
                break;
            case 123: //shoot
                //if (pathTimer.getElapsedTime() > AUTO_GARDEN_WAIT_TIME_MS) {

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();
                    turret.resetTurretHeading();

                    follower.followPath(flowerPrepareScorePark, true);

                    setPathState(199);
                //}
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
            case 200:

                break;
        }
    }


    @Override
    public void buildPaths() {
        startScore = follower.pathBuilder()
                .addPath(new BezierLine(startPose, scorePose))
                .setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading())
                .build();

        scoreGarden = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, gardenPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), gardenPose.getHeading())
                .build();

        gardenScore = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, scorePose))
                .setLinearHeadingInterpolation(gardenPose.getHeading(), scorePose.getHeading())
                .build();

        //first tip successful
        gardenFlowerPrepareScore = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, fieldCrossingPoseAudience))
                .setLinearHeadingInterpolation(gardenPose.getHeading(), fieldCrossingPoseAudience.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseAudience, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseAudience.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();


        flowerPrepareScoreFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();

        //first tip failed
        scoreFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(scorePose.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();


        flowerPrepareAudienceFlowerPrepareScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseAudience, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseAudience.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();

        //common for flower pickip
        flowerPrepareFlowerAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseAudience, flowerPoseAudience))
                .setLinearHeadingInterpolation(flowerPreparePoseAudience.getHeading(), flowerPoseAudience.getHeading())
                .build();

        flowerFlowerPrepareAudience = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseAudience, flowerPreparePoseAudience))
                .setLinearHeadingInterpolation(flowerPoseAudience.getHeading(), flowerPreparePoseAudience.getHeading())
                .build();


        flowerPrepareFlowerScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, flowerPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), flowerPoseScore.getHeading())
                .build();

        flowerFlowerPrepareScore = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(flowerPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();


        flowerPrepareScorePark = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, fieldCrossingPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), fieldCrossingPoseScore.getHeading())
                .addPath(new BezierLine(fieldCrossingPoseScore, parkPose))
                .setLinearHeadingInterpolation(fieldCrossingPoseScore.getHeading(), parkPose.getHeading())
                .build();
    }
}
