package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.ShootingZone;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto RED SCORE", group = "BioBuzz")
public class AutoRedScore extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.RED_SCORE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_SCORE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_SCORE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose controlScoreToParkPose = new Pose(BioBuzzDashboard.RED_SCORE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            119, BioBuzzDashboard.RED_SCORE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose parkPose = new Pose(BioBuzzDashboard.RED_SCORE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.RED_SCORE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.RED_SCORE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startPark;

    public AutoRedScore() {
        super("RED SCORE", BioBuzzDashboard.ALLIANCE_RED,
                Turret.RED_SCORE_AUTO_SERVO_POSITION);
    }

    @Override
    protected Pose getStartPose() {
        return startPose;
    }

    @Override
    protected void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (pathTimer.getElapsedTime() > 8000) {//wait 15 seconds to start shooter
                    turret.setServoPosition(0.485, 0.485);
                    shooters.setShootingLocation(ShootingZone.MEDIUM);
                    startShooter(Shooter.kTargetSpeedMediumPollen);

//                    try {
//                        warmUpShooter();
//                    } catch (InterruptedException e) {
//                        throw new RuntimeException(e);
//                    }

                    pathTimer.resetTimer();

                    setPathState(1);
                }
                break;
            case 1:
                if (shooters.isPollenFlyWheelReady() ||
                        pathTimer.getElapsedTime() > 12000) { //wait 7 more seconds to shoot

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();

                    setPathState(2);
                }
                break;
            case 2:
                if (pathTimer.getElapsedTime() > 2000) //wait for 2 second to complete shooting
                {
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    pathTimer.resetTimer();

                    setPathState(3);
                }
                break;
            case 3:
                if (pathTimer.getElapsedTime() > 1000) { //try shoot if stuck
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();

                    setPathState(4);
                }
                break;
            case 4:
                if (pathTimer.getElapsedTime() > 1000)
                {
                    turret.resetTurretHeading();
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();

                    follower.followPath(startPark, true); //grab garden

                    setPathState(100);
                }
                break;
            case 100: //end of auto
                if (!follower.isBusy()) {
                    setPathState(-1);
                }
                break;
        }
    }

    @Override
    public void buildPaths() {
        startPark = follower.pathBuilder()
                .addPath(new BezierLine(startPose, controlScoreToParkPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), controlScoreToParkPose.getHeading())
                .addPath(new BezierLine(controlScoreToParkPose, parkPose))
                .setLinearHeadingInterpolation(controlScoreToParkPose.getHeading(), parkPose.getHeading())
                .build();
    }
}
