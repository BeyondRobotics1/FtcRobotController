package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shared controls for the pollen and nectar flywheels. */
public abstract class FlywheelShooterGroup<T extends FlywheelShooter> {
    // Set true for FTCLib in Auto, TeleOp and the single-flywheel shooting tests.
    // The Hub tuner and ShooterWarmupTest use REV-specific coefficients and stay on the Hub.
    private static final boolean USE_SOFTWARE_PID = false;

    public static FlywheelShooterGroup<?> create(HardwareMap hardwareMap, LinearOpMode mode) {
        return USE_SOFTWARE_PID ? new ShooterGroup(hardwareMap, mode)
                : new VelocityPIDFShooterGroup(hardwareMap, mode);
    }

    @FunctionalInterface
    protected interface Factory<T extends FlywheelShooter> {
        T create(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
                 double farFar, double far, double medium, double near, double standby, double auto);
    }

    private final T pollenShooter;
    private final T nectarShooter;
    private boolean pollenShooterEnabled = true;
    private boolean nectarShooterEnabled = true;

    protected FlywheelShooterGroup(HardwareMap hardwareMap, LinearOpMode mode, Factory<T> factory) {
        pollenShooter = factory.create(hardwareMap, mode, "pollenFlywheel",
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_FAR_FAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_FAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_MEDIUM,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_NEAR,
                VelocityPIDFShooter.POLLEN_TARGET_SPEED_STANDBY,
                VelocityPIDFShooter.TARGET_SPEED_AUTO);

        // Auto uses pollen only. Keep nectar at its standby speed if enabled in that zone.
        nectarShooter = factory.create(hardwareMap, mode, "nectarFlywheel",
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_FAR_FAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_FAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_MEDIUM,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_NEAR,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_STANDBY,
                VelocityPIDFShooter.NECTAR_TARGET_SPEED_STANDBY);
    }

    public void doFlyWheelPID() {
        doFlyWheelPID(0);
    }

    public void doFlyWheelPID(double pollenOffset) {
        if (pollenShooterEnabled) {
            pollenShooter.doFlyWheelPID(pollenOffset);
        }
        if (nectarShooterEnabled) {
            nectarShooter.doFlyWheelPID();
        }
    }

    public void doTwoStageFlyWheelPID(double transitionPercent) {
        doTwoStageFlyWheelPID(transitionPercent, 0);
    }

    public void doTwoStageFlyWheelPID(double transitionPercent, double pollenOffset) {
        if (pollenShooterEnabled) {
            pollenShooter.doTwoStageFlyWheelPID(transitionPercent, pollenOffset);
        }
        if (nectarShooterEnabled) {
            nectarShooter.doTwoStageFlyWheelPID(transitionPercent);
        }
    }

    public void stop() {
        pollenShooter.stop();
        nectarShooter.stop();
    }

    /** Request a normalized velocity for each enabled flywheel. */
    public void setPower(double normalizedSpeed) {
        if (pollenShooterEnabled) {
            pollenShooter.setPower(normalizedSpeed);
        }
        if (nectarShooterEnabled) {
            nectarShooter.setPower(normalizedSpeed);
        }
    }

    public void enablePollenShooter(boolean enabled) {
        if (pollenShooterEnabled && !enabled) {
            pollenShooter.stop();
        }
        pollenShooterEnabled = enabled;
    }

    public void togglePollenShooter() {
        enablePollenShooter(!pollenShooterEnabled);
    }

    public void enableNectarShooter(boolean enabled) {
        if (nectarShooterEnabled && !enabled) {
            nectarShooter.stop();
        }
        nectarShooterEnabled = enabled;
    }

    public void toggleNectarShooter() {
        enableNectarShooter(!nectarShooterEnabled);
    }

    public void setPollenShootingLocation(ShootingZone position) {
        if (pollenShooterEnabled) {
            pollenShooter.setShootingLocation(position);
        }
    }

    public void setNectarShootingLocation(ShootingZone position) {
        if (nectarShooterEnabled) {
            nectarShooter.setShootingLocation(position);
        }
    }

    public void setShootingLocation(ShootingZone position) {
        setPollenShootingLocation(position);
        setNectarShootingLocation(position);
    }

    public double getTotalCurrentAmps() {
        return (pollenShooterEnabled ? pollenShooter.getCurrentAmps() : 0)
                + (nectarShooterEnabled ? nectarShooter.getCurrentAmps() : 0);
    }

    public T getPollenShooter() {
        return pollenShooter;
    }

    public T getNectarShooter() {
        return nectarShooter;
    }

    public boolean isPollenFlyWheelReady() {
        return pollenShooterEnabled && pollenShooter.getIsFlyWheelReady();
    }

    public boolean isNectarFlyWheelReady() {
        return nectarShooterEnabled && nectarShooter.getIsFlyWheelReady();
    }
}
