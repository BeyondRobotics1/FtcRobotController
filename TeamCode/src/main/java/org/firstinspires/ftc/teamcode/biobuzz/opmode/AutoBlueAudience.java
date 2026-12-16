package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto BLUE AUDIENCE", group = "BioBuzz")
public class AutoBlueAudience extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.BLUE_AUDIENCE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_AUDIENCE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_AUDIENCE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose shootingPose = new Pose(BioBuzzDashboard.BLUE_AUDIENCE_TARGET_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.FIELD_SIZE_INCHES - 17, Math.toRadians(-90));

    private final Pose flowerPreparePoseScore = new Pose(47, 117, Math.toRadians(90));
    private final Pose flowerPoseScore = new Pose(47, 127.5, Math.toRadians(90));

    private final Pose controlScoreToFlowerPrepare = new Pose(48, 109, Math.toRadians(90));

    private final Pose parkPose = new Pose(BioBuzzDashboard.BLUE_AUDIENCE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_AUDIENCE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_AUDIENCE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startToShoot;
    private PathChain shootToFlowerPrepare, flowerPrepareToFlower, flowerToFlowerPrepare;
    private PathChain flowerPrepareToPark;

    public AutoBlueAudience() {
        super("BLUE AUDIENCE", BioBuzzDashboard.ALLIANCE_RED,
                Turret.BLUE_AUDIENCE_AUTO_SERVO_POSITION);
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
                follower.followPath(startToShoot, true); //move to shooting pose
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) //at shooting pose
                {
                    pathTimer.resetTimer();
                    setPathState(2);
                }
                break;
            case 2:
                if(pathTimer.getElapsedTime() > AUTO_RED_SCORE_SIDE_WAIT_TIME_MS) //wait for audience side done
                {
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();

                    setPathState(3);
                }
                break;
            case 3:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS) { //shoot

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    turret.setServoPosition(0.04, 0.04);

                    follower.followPath(shootToFlowerPrepare, true); //move to flow setup

                    setPathState(4);
                }
                break;
            case 4:
                if (!follower.isBusy()) //move to flowe to pickup pollens
                {
                    wedge.down();;
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    follower.followPath(flowerPrepareToFlower, true); //move to flower
                    pathTimer.resetTimer();

                    setPathState(5);
                }
                break;
            case 5:
                if (pathTimer.getElapsedTime() > AUTO_FLOWER_WAIT_TIME_MS) { //pickup

                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    pathTimer.resetTimer();

                    setPathState(6);
                }
                break;
            case 6:
                if (pathTimer.getElapsedTime() > 500) //shoot
                {
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();

                    setPathState(7);
                }
                break;
            case 7:
                if (pathTimer.getElapsedTime() > AUTO_SHOOT_WAIT_TIME_MS+1000)
                {
                    follower.followPath(flowerToFlowerPrepare, true); //move to flow setup

                    setPathState(8);
                }
                break;
            case 8:
                if (!follower.isBusy())
                {
                    wedge.up();
                    turret.resetTurretHeading();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();

                    follower.followPath(flowerPrepareToPark, true); //move to flow setup
                    setPathState(100);
                }
                break;

            case 100:
                if (!follower.isBusy())
                {
                    setPathState(-1);
                }
                break;
        }
    }

    @Override
    public void buildPaths() {
        startToShoot = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootingPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootingPose.getHeading())
                .build();

        shootToFlowerPrepare = follower.pathBuilder()
                .addPath(new BezierLine(shootingPose, controlScoreToFlowerPrepare))
                .setLinearHeadingInterpolation(shootingPose.getHeading(), controlScoreToFlowerPrepare.getHeading())
                .addPath(new BezierLine(controlScoreToFlowerPrepare, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(controlScoreToFlowerPrepare.getHeading(), flowerPreparePoseScore.getHeading())
                .build();

        flowerPrepareToFlower = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, flowerPoseScore))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), flowerPoseScore.getHeading())
                .build();

        flowerToFlowerPrepare = follower.pathBuilder()
                .addPath(new BezierLine(flowerPoseScore, flowerPreparePoseScore))
                .setLinearHeadingInterpolation(flowerPoseScore.getHeading(), flowerPreparePoseScore.getHeading())
                .build();

        flowerPrepareToPark = follower.pathBuilder()
                .addPath(new BezierLine(flowerPreparePoseScore, parkPose))
                .setLinearHeadingInterpolation(flowerPreparePoseScore.getHeading(), parkPose.getHeading())
                .build();
    }
}

