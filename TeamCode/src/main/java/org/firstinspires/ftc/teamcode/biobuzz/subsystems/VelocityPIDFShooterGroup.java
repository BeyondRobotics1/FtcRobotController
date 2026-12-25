package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class VelocityPIDFShooterGroup extends FlywheelShooterGroup<VelocityPIDFShooter> {
    public VelocityPIDFShooterGroup(HardwareMap hardwareMap, LinearOpMode mode) {
        super(hardwareMap, mode, VelocityPIDFShooter::new);
    }
}
