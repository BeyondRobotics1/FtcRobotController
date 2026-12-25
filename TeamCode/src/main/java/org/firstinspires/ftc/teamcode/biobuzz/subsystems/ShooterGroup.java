package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShooterGroup extends FlywheelShooterGroup<Shooter> {
    public ShooterGroup(HardwareMap hardwareMap, LinearOpMode mode) {
        super(hardwareMap, mode, Shooter::new);
    }
}
