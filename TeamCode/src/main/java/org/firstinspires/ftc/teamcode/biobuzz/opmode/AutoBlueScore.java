package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto BLUE SCORE", group = "BioBuzz - A")
public class AutoBlueScore extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose gardenPose = new Pose(BioBuzzDashboard.BLUE_GARDEN_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_GARDEN_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_GARDEN_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose shootingPoseAudience = new Pose(55, 16, Math.toRadians(180));//54, 17
    private final Pose shootingAudienceGardenControlPose = new Pose(41, 9, Math.toRadians(180));

    private final Pose fieldCrossingPose = new Pose(26, 40, Math.toRadians(90));

    private final Pose flowerPreparePose = new Pose(22, 47, Math.toRadians(180));
    private final Pose flowerPose = new Pose(14.25, 47, Math.toRadians(180));

    private final Pose parkPose = new Pose(BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startToShootingAudience, shootingAudienceToGarden, gardenToShootingAudience;

    //first tip failed path
    private PathChain shootingToFlowerPrepare, flowerPrepareToShooting;

    //common to both scenarios
    private PathChain flowerPrepareToFlower, flowerToFlowerPrepare;

    private PathChain shootingToPark;

    public AutoBlueScore() {
        super("BLUE SCORE", BioBuzzDashboard.ALLIANCE_BLUE,
                Turret.BLUE_SCORE_AUTO_SERVO_POSITION);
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
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) //wait to complete shooting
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
                    setPathState(100);
                }
                break;

            case 100: //pickup pollens at garden & shoot at audience side
                if (pathTimer.getElapsedTime() > AUTO_GARDEN_WAIT_TIME_MS) {
                    follower.followPath(gardenToShootingAudience, true);
                    setPathState(101);
                }
                break;
            case 101:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(102);
                }
                break;
            case 102: //wait other side to finish
                if (pathTimer.getElapsedTime() > AUTO_RED_AUDIENCE_SIDE_WAIT_TIME_MS)
                {
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();
                    setPathState(200);
                }
                break;
            case 200:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) {
                    wedge.down();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    follower.followPath(shootingToFlowerPrepare, true);

                    setPathState(201);
                }
                break;
            case 201:
                if (!follower.isBusy()) {
                    wedge.down();
                    pathTimer.resetTimer();
                    setPathState(202);
                }
                break;
            case 202:
                if (pathTimer.getElapsedTime() > AUTO_WEDGE_DOWN_WAIT_TIME_MS) {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareToFlower, true); //move to flower
                    pathTimer.resetTimer();
                    setPathState(203);
                }
                break;
            case 203:
                if (pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) {
                    follower.followPath(flowerToFlowerPrepare, true);
                    setPathState(204);
                }
                break;
            case 204:
                if (!follower.isBusy()) {
                    wedge.up();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    follower.followPath(flowerPrepareToShooting, true);
                    setPathState(205);
                }
                break;
            case 205:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(300);
                }
                break;

            case 300:
                if (shooters.isPollenFlyWheelReady() ||
                        pathTimer.getElapsedTime() > 2800) {//stabilize
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();
                    setPathState(301);
                }
                break;
            case 301:
                if(pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS)
                {
                    wedge.up();
                    turret.resetTurretHeading();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();

                    follower.followPath(shootingToPark, true);

                    setPathState(302);
                }
                break;
            case 302:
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


        //first tip failed
        shootingToFlowerPrepare = follower.pathBuilder()
                .addPath(new BezierLine(shootingPoseAudience, flowerPreparePose))
                .setLinearHeadingInterpolation(shootingPoseAudience.getHeading(), flowerPreparePose.getHeading())
                .build();

        flowerPrepareToShooting = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePose, shootingPoseAudience))
                .setLinearHeadingInterpolation(flowerPreparePose.getHeading(), shootingPoseAudience.getHeading())
                .build();

        //common for flower pickip
        flowerPrepareToFlower = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePose, flowerPose))
                .setLinearHeadingInterpolation(flowerPreparePose.getHeading(), flowerPose.getHeading())
                .build();

        flowerToFlowerPrepare = follower.pathBuilder()
                .addPath(new BezierLine(flowerPose, flowerPreparePose))
                .setLinearHeadingInterpolation(flowerPose.getHeading(), flowerPreparePose.getHeading())
                .build();


        shootingToPark = follower.pathBuilder()
                .addPath(new BezierLine(shootingPoseAudience, fieldCrossingPose))
                .setLinearHeadingInterpolation(shootingPoseAudience.getHeading(), fieldCrossingPose.getHeading())
                .addPath(new BezierLine(fieldCrossingPose, parkPose))
                .setLinearHeadingInterpolation(fieldCrossingPose.getHeading(), parkPose.getHeading())
                .build();
    }
}
