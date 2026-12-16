package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShooterGroup {
    private Shooter pollenShooter;
    private Shooter nectarShooter;

    private boolean nectarShooterEnabled;
    private boolean pollenShooterEnabled;

    public ShooterGroup(HardwareMap hardwareMap, LinearOpMode linearOpMode){
        pollenShooter = new Shooter(hardwareMap,
                linearOpMode,
                "pollenFlywheel",
                Shooter.kPPollen,
                Shooter.kIPollen,
                Shooter.kDPollen,
                Shooter.kFPollen,
                Shooter.kTargetSpeedFarFarPollen,
                Shooter.kTargetSpeedFarPollen,
                Shooter.kTargetSpeedMediumPollen,
                Shooter.kTargetSpeedNearPollen,
                Shooter.kTargetSpeedStandByPollen,
                Shooter.kTargetSpeedAutoAtFlower);

        nectarShooter = new Shooter(hardwareMap,
                linearOpMode,
                "nectarFlywheel",
                Shooter.kPNectar,
                Shooter.kINectar,
                Shooter.kDNectar,
                Shooter.kFNectar,
                Shooter.kTargetSpeedFarFarNectar,
                Shooter.kTargetSpeedFarNectar,
                Shooter.kTargetSpeedMediumNectar,
                Shooter.kTargetSpeedNearNectar,
                Shooter.kTargetSpeedStandByNectar,
                Shooter.kTargetSpeedAutoAtFlower);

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

    public Shooter getPollenShooter()
    {
        return pollenShooter;
    }

    public Shooter getNectarShooter()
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
