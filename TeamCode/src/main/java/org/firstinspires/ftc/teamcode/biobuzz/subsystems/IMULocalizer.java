package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.biobuzz.opmode.BioBuzzDashboard;

public class IMULocalizer {

    public enum TurretZone
    {
        NOT_IN_SHOOTING_ZONE,
        NEAR_SHOOTING_ZONE,
        MEDIUM_SHOOTING_ZONE,
        FAR_SHOOTING_ZONE,
        FAR_FAR_SHOOTING_ZONE,
    }

    //cann't shoot when robot is in the middle of the field
    public static final double RIGHT_Y_SHOOTING_LIMIT_INCHES = 24;//
    public static final double LEFT_Y_SHOOTING_LIMIT_INCHES = BioBuzzDashboard.FIELD_SIZE_INCHES - RIGHT_Y_SHOOTING_LIMIT_INCHES;


    public static final double FAR_FAR_ZONE_DISTANCE_INCHES = 60;//;
    public static final double FAR_ZONE_DISTANCE_INCHES = 50;//;
    public static final double MEDIUM_ZONE_DISTANCE_INCHES = 40;//;

    private static final double FIELD_MIDPOINT_Y_INCHES = BioBuzzDashboard.FIELD_SIZE_INCHES / 2.0;

    LinearOpMode mode;
    GoBildaPinpointDriver pinpoint;

    Pose2D startPose;
    Pose2D targetPose;

    double robotDistanceToGoal = 0.;
    private double pollenTurretDistanceToGoal;
    private double nectarTurretDistanceToGoal;
    int alliance = BioBuzzDashboard.ALLIANCE_BLUE;

    double botHeadingDegrees;
    double x, y; //coordinates in INCH
    boolean isHeadingToGoal = true; //is robot heading to the hiv
    boolean isAudienceSide = true; //is robot is audience side
    TurretZone pollenTurretZone = TurretZone.MEDIUM_SHOOTING_ZONE;
    TurretZone nectarTurretZone = TurretZone.MEDIUM_SHOOTING_ZONE;

    public IMULocalizer(HardwareMap hardwareMap, LinearOpMode mode,
                        Pose2D robotPose,
                        int alliance)
    {
        this.alliance = alliance;
        this.mode = mode;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Configure the sensor
        configurePinpoint();

        // Set the location of the robot - this should be the place you are starting the robot from
        //pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        this.startPose = new Pose2D(DistanceUnit.INCH,
                robotPose.getX(DistanceUnit.INCH),
                robotPose.getY(DistanceUnit.INCH),
                AngleUnit.DEGREES,
                robotPose.getHeading(AngleUnit.DEGREES));
        pinpoint.setPosition(robotPose);

        updatePose(robotPose);
    }

    public double getHeading()
    {
        return botHeadingDegrees;
    }

    //return robot's current X, Y position
    public double getX()
    {
        return x;
    }

    public double getY()
    {
        return y;
    }

    //return the hiv target X, Y position
    //the target position changes according to robot's position
    public double getX0()
    {
        return targetPose.getX(DistanceUnit.INCH);
    }

    public double getY0()
    {
        return targetPose.getY(DistanceUnit.INCH);
    }

    public double getRobotDistanceToGoal()
    {
        return  robotDistanceToGoal;
    }

    /** Returns the horizontal distance in inches from the pollen turret pivot to the selected goal. */
    public double getPollenTurretDistanceToGoal() {
        return pollenTurretDistanceToGoal;
    }

    /** Returns the horizontal distance in inches from the nectar turret pivot to the selected goal. */
    public double getNectarTurretDistanceToGoal() {
        return nectarTurretDistanceToGoal;
    }

    public boolean isHeadingToGoal() {
        return isHeadingToGoal;
    }

    //check if robot is in audience side
    public boolean isAudienceSide()
    {
        return isAudienceSide;
    }

    public TurretZone getPollenTurretZone() {
        return pollenTurretZone;
    }

    public TurretZone getNectarTurretZone() {
        return nectarTurretZone;
    }

    public void setIMUPoseToRobotStartPose()
    {
        if(pinpoint != null)
            pinpoint.setPosition(startPose);
    }

    public void setIMUPose(Pose2D robotPose)
    {
        if(pinpoint != null)
            pinpoint.setPosition(robotPose);
    }

    public boolean update()
    {
        if(pinpoint == null)
            return false;

        // read from odometry pinpoint
        pinpoint.update();

        updatePose(pinpoint.getPosition());
        return true;
    }

    private void updatePose(Pose2D pose) {
        x = pose.getX(DistanceUnit.INCH);
        y = pose.getY(DistanceUnit.INCH);
        botHeadingDegrees = pose.getHeading(AngleUnit.DEGREES);

        updateTargetPose();
        updateGoalDistances();
        detectTurretZone(y);
    }

    private void updateTargetPose() {
        // The lower-Y half is Red Audience and Blue Score.
        boolean lowerHalf = y <= FIELD_MIDPOINT_Y_INCHES;
        if (alliance == BioBuzzDashboard.ALLIANCE_RED) {
            isAudienceSide = lowerHalf;
            targetPose = isAudienceSide ? BioBuzzDashboard.RED_AUDIENCE_TARGET_POSE
                    : BioBuzzDashboard.RED_SCORE_TARGET_POSE;
        } else {
            isAudienceSide = !lowerHalf;
            targetPose = isAudienceSide ? BioBuzzDashboard.BLUE_AUDIENCE_TARGET_POSE
                    : BioBuzzDashboard.BLUE_SCORE_TARGET_POSE;
        }
    }

    private void updateGoalDistances() {
        double goalDx = getX0() - x;
        double goalDy = getY0() - y;
        robotDistanceToGoal = Math.hypot(goalDx, goalDy);

        // Rotate the field-space goal vector into the robot's forward/left axes.
        double headingRadians = Math.toRadians(botHeadingDegrees);
        double cosHeading = Math.cos(headingRadians);
        double sinHeading = Math.sin(headingRadians);
        double goalForward = goalDx * cosHeading + goalDy * sinHeading;
        double goalLeft = -goalDx * sinHeading + goalDy * cosHeading;

        pollenTurretDistanceToGoal = Math.hypot(
                goalForward - Turret.POLLEN_TURRET_FORWARD_OFFSET_INCHES,
                goalLeft - Turret.POLLEN_TURRET_LEFT_OFFSET_INCHES);
        nectarTurretDistanceToGoal = Math.hypot(
                goalForward - Turret.NECTAR_TURRET_FORWARD_OFFSET_INCHES,
                goalLeft - Turret.NECTAR_TURRET_LEFT_OFFSET_INCHES);
    }

    private void detectTurretZone(double y) {
//        // Existing zone classification. Goal selection uses the field midpoint.
//        pollenTurretZone = y <= LEFT_Y_SHOOTING_LIMIT_INCHES || y >= RIGHT_Y_SHOOTING_LIMIT_INCHES
//                ? TurretZone.MEDIUM_SHOOTING_ZONE : TurretZone.NOT_IN_SHOOTING_ZONE;

        if(y >= LEFT_Y_SHOOTING_LIMIT_INCHES || y <= RIGHT_Y_SHOOTING_LIMIT_INCHES)
        {
            if(pollenTurretDistanceToGoal < MEDIUM_ZONE_DISTANCE_INCHES)
                pollenTurretZone = TurretZone.NEAR_SHOOTING_ZONE;
            else if ( pollenTurretDistanceToGoal >= MEDIUM_ZONE_DISTANCE_INCHES &&
                    pollenTurretDistanceToGoal < FAR_ZONE_DISTANCE_INCHES)
                pollenTurretZone = TurretZone.MEDIUM_SHOOTING_ZONE;
            else if ( pollenTurretDistanceToGoal >= FAR_ZONE_DISTANCE_INCHES &&
                    pollenTurretDistanceToGoal < FAR_FAR_ZONE_DISTANCE_INCHES)
                pollenTurretZone = TurretZone.FAR_SHOOTING_ZONE;
            else
                pollenTurretZone = TurretZone.FAR_FAR_SHOOTING_ZONE;

            if(nectarTurretDistanceToGoal < MEDIUM_ZONE_DISTANCE_INCHES)
                nectarTurretZone = TurretZone.NEAR_SHOOTING_ZONE;
            else if ( nectarTurretDistanceToGoal >= MEDIUM_ZONE_DISTANCE_INCHES &&
                    nectarTurretDistanceToGoal < FAR_ZONE_DISTANCE_INCHES)
                nectarTurretZone = TurretZone.MEDIUM_SHOOTING_ZONE;
            else if ( nectarTurretDistanceToGoal >= FAR_ZONE_DISTANCE_INCHES &&
                    nectarTurretDistanceToGoal < FAR_FAR_ZONE_DISTANCE_INCHES)
                nectarTurretZone = TurretZone.FAR_SHOOTING_ZONE;
            else
                nectarTurretZone = TurretZone.FAR_FAR_SHOOTING_ZONE;

        }
        else
        {
            pollenTurretZone = TurretZone.NOT_IN_SHOOTING_ZONE;
            nectarTurretZone = TurretZone.NOT_IN_SHOOTING_ZONE;
        }

    }


    public void configurePinpoint(){
        /*
         *  Set the odometry pod positions relative to the point that you want the position to be measured from.
         *
         *  The X pod offset refers to how far sideways from the tracking point the X (forward) odometry pod is.
         *  Left of the center is a positive number, right of center is a negative number.
         *
         *  The Y pod offset refers to how far forwards from the tracking point the Y (strafe) odometry pod is.
         *  Forward of center is a positive number, backwards is a negative number.
         */
        //118, -143.6
        pinpoint.setOffsets(96, -135.22, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
         * Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
         * the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
         * If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
         * number of ticks per unit of your odometry pod.  For example:
         *     pinpoint.setEncoderResolution(13.26291192, DistanceUnit.MM);
         */
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        /*
         * Set the direction that each of the two odometry pods count. The X (forward) pod should
         * increase when you move the robot forward. And the Y (strafe) pod should increase when
         * you move the robot to the left.
         */
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);

        /*
         * Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
         * The IMU will automatically calibrate when first powered on, but recalibrating before running
         * the robot is a good idea to ensure that the calibration is "good".
         * resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
         * This is recommended before you run your autonomous, as a bad initial calibration can cause
         * an incorrect starting value for x, y, and heading.
         */
        pinpoint.resetPosAndIMU();
    }

}
