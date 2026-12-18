package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Groups the BioBuzz flywheels that use the REV Hub velocity PIDF controller. */
public class VelocityPIDFShooterGroup {
    private final VelocityPIDFShooter pollenShooter;
    private final VelocityPIDFShooter nectarShooter;
    private boolean nectarShooterEnabled;
    private boolean pollenShooterEnabled;

    public VelocityPIDFShooterGroup(HardwareMap hardwareMap, LinearOpMode linearOpMode) {
        pollenShooter = new VelocityPIDFShooter(
                hardwareMap,
                linearOpMode,
                "pollenFlywheel",
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_FAR_FAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_FAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_MEDIUM,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_NEAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_STANDBY,
                VelocityPIDFShooter.TARGET_SPEED_AUTO_AT_FLOWER);

        //pollenShooter.setPIDParameters(5, 5, 5, 17);
        //pollenShooter.setPIDParameters(10, 3, 0, 10);

        // Enable when the nectar flywheel is installed and configured.
        nectarShooter = new VelocityPIDFShooter(
                hardwareMap,
                linearOpMode,
                "nectarFlywheel",
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_FAR_FAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_FAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_MEDIUM,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_NEAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_STANDBY,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_STANDBY);

        //by default, shooters are enabled
        pollenShooterEnabled = true;
        nectarShooterEnabled = true;
    }

    public void doFlyWheelPID() {

        if(pollenShooterEnabled)
            pollenShooter.doFlyWheelPID();

        if (nectarShooterEnabled) {
            nectarShooter.doFlyWheelPID();
        }
    }

    /** Advance both enabled controllers on the same bulk-cache cycle. */
    public void doTwoStageFlyWheelPID(double transitionPercent) {
        if (pollenShooterEnabled) {
            pollenShooter.doTwoStageFlyWheelPID(transitionPercent);
        }
        if (nectarShooterEnabled) {
            nectarShooter.doTwoStageFlyWheelPID(transitionPercent);
        }
    }

    public void stop() {
        pollenShooter.stop();
        nectarShooter.stop();
    }

    /** Sets a normalized velocity request for each installed flywheel. */
    public void setPower(double normalizedSpeed) {

        if(pollenShooterEnabled)
            pollenShooter.setPower(normalizedSpeed);

        if (nectarShooterEnabled) {
            nectarShooter.setPower(normalizedSpeed);
        }
    }

    //enable disable pollen shooter
    public void enablePollenShooter(boolean tf)
    {
        if (pollenShooterEnabled && !tf) {
            pollenShooter.stop();
        }
        pollenShooterEnabled = tf;
    }

    public void togglePollenShooter()
    {

        pollenShooterEnabled = !pollenShooterEnabled;

        if(!pollenShooterEnabled)
            pollenShooter.stop();
    }

    //enable disable nectar shooter
    public void enableNectarShooter(boolean tf)
    {
        if (nectarShooterEnabled && !tf) {
            nectarShooter.stop();
        }
        nectarShooterEnabled = tf;
    }

    public void toggleNectarShooter()
    {
        nectarShooterEnabled = !nectarShooterEnabled;

        if(!nectarShooterEnabled)
            nectarShooter.stop();
    }

    public void setPollenShootingLocation(ShootingZone position)
    {
        if(pollenShooterEnabled)
            pollenShooter.setShootingLocation(position);
    }

    public void setNectarShootingLocation(ShootingZone position)
    {
        if(nectarShooterEnabled)
            nectarShooter.setShootingLocation(position);
    }

    public void setShootingLocation(ShootingZone position) {

        setPollenShootingLocation(position);
        setNectarShootingLocation(position);
    }

    public double getTotalCurrentAmps() {
        double totalCurrent = pollenShooter.getCurrentAmps();

        if (nectarShooterEnabled) {
            totalCurrent += nectarShooter.getCurrentAmps();
        }

        return totalCurrent;
    }

    public VelocityPIDFShooter getPollenShooter()
    {
        return pollenShooter;
    }

    public VelocityPIDFShooter getNectarShooter()
    {
        return nectarShooter;
    }

    public boolean isPollenFlyWheelReady() {

        return pollenShooterEnabled && pollenShooter.getIsFlyWheelReady();
    }

    public boolean isNectarFlyWheelReady() {
        return nectarShooterEnabled && nectarShooter.getIsFlyWheelReady();
    }
}
