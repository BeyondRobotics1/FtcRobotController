package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

@Autonomous(name = "BioBuzz Auto BLUE SCORE", group = "BioBuzz")
public class AutoBlueScore extends BioBuzzAutoBase {
    private final Pose startPose = new Pose(BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_START_POSE.getHeading(AngleUnit.RADIANS));
    private final Pose gardenPose = new Pose(BioBuzzDashboard.BLUE_GARDEN_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_GARDEN_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_GARDEN_POSE.getHeading(AngleUnit.RADIANS));

    private final Pose scorePose = new Pose(56, 7, Math.toRadians(180));
    private final Pose controlScoreToParkPose = new Pose(36, 30, Math.toRadians(90));

    private final Pose parkPose = new Pose(BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getX(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getY(DistanceUnit.INCH),
            BioBuzzDashboard.BLUE_SCORE_AUTO_PARK_POSE.getHeading(AngleUnit.RADIANS));

    private PathChain startScore, scoreGarden, gardenScore, scorePark;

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
                if (pathTimer.getElapsedTime() > 2000) { //wait 2 second to shoot

                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();

                    setPathState(3);
                }
                break;
            case 3:
                if (pathTimer.getElapsedTime() > 2000) //wait for 2 second to complete shooting
                {
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();

                    pathTimer.resetTimer();

                    setPathState(4);
                }
                break;
            case 4:
                if (pathTimer.getElapsedTime() > 500) { //try shoot if stuck
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();

                    pathTimer.resetTimer();

                    setPathState(10);
                }
                break;

            case 10:
                if (pathTimer.getElapsedTime() > 1000) //wait for 1 second to complete shooting
                {
                    intake.setIntakeMode(Intake.IntakeMode.IN);
                    triggers.close();

                    follower.followPath(scoreGarden, true); //grab garden

                    setPathState(11);
                }
                break;
            case 11:
                if (!follower.isBusy()) {
                    pathTimer.resetTimer();
                    setPathState(12);
                }
                break;
            case 12:
                if (pathTimer.getElapsedTime() > 2000) {
                    follower.followPath(gardenScore, true); //grab garden
                    setPathState(13);
                }
                break;
            case 13:
                if (!follower.isBusy()) {
                    intake.setIntakeMode(Intake.IntakeMode.FEED);
                    triggers.open();
                    pathTimer.resetTimer();
                    setPathState(14);
                }
                break;
            case 14:
                if (pathTimer.getElapsedTime() > 1000)
                {
                    intake.setIntakeMode(Intake.IntakeMode.IDLE);
                    triggers.close();
                    stopShooter();

                    follower.followPath(scorePark, true); //grab garden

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

        scorePark = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, controlScoreToParkPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), controlScoreToParkPose.getHeading())
                .addPath(new BezierLine(controlScoreToParkPose, parkPose))
                .setLinearHeadingInterpolation(controlScoreToParkPose.getHeading(), parkPose.getHeading())
                .build();
    }
}
