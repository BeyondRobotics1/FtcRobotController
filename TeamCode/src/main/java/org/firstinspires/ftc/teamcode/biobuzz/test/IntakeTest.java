package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.BeamBreakers;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Wedge;

//@Disabled

@TeleOp(name = "Intake Test", group = "BioBuzz Test")
public class IntakeTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException
    {
        Intake intake = new Intake(hardwareMap, this);
        BeamBreakers beamBreaker = new BeamBreakers(hardwareMap, this);

        Wedge wedge= new Wedge(hardwareMap);
        wedge.up();;

        telemetry.addData("gamepad1.a", "intake/transfer");
        telemetry.addData("gamepad1.b", "intake");
        telemetry.addData("gamepad1.y", "feed");
        telemetry.addData("gamepad1.x", "spit out");
        telemetry.addData("gamepad1.dpad_up", "transfer only");
        telemetry.addData("gamepad1.dpad_down", "full spit out");
        telemetry.addData("gamepad1.left_stick_y up", "outtake");
        telemetry.addData("gamepad1.left_stick_y down", "intake");

        telemetry.update();

        waitForStart();

        if(isStopRequested()) return;

        while(!isStopRequested() && opModeIsActive())
        {
            int count = beamBreaker.detect();
            telemetry.addData("Pollen/Nectar count", count);

            if(gamepad1.right_bumper) {
                if (count > 4) {
                    intake.setIntakeMode(Intake.IntakeMode.ALL_OUT);
                }
                else if (count == 4) {
                    intake.intake(0.2,0);
                }
                else if (count == 3) {
                    intake.intake(0.9,0.7);
                }
                else if (count >= 1){
                    intake.intake(0.9,0.8);
                }
                else
                {
                    intake.intake(0.9,0.9);
                }
            }
            else if(gamepad1.a)
                intake.setIntakeMode(Intake.IntakeMode.IN);
            else if(gamepad1.b)
                intake.setIntakeMode(Intake.IntakeMode.INTAKE_ONLY);
            else if(gamepad1.y)
                intake.setIntakeMode(Intake.IntakeMode.FEED);
            else if(gamepad1.x)
                intake.setIntakeMode(Intake.IntakeMode.OUT);
            else if(gamepad1.dpad_down)
                intake.setIntakeMode(Intake.IntakeMode.ALL_OUT);
            else if(gamepad1.dpad_up)
                intake.setIntakeMode(Intake.IntakeMode.TRANSFER_ONLY);
            else
            {
                double intakePower = -gamepad1.left_stick_y;
                if (intakePower >= 0) {
                    intake.outtake(intakePower, intakePower);
                } else {
                    intake.intake(intakePower);
                }

                telemetry.addData("Power", intakePower);
            }


            telemetry.update();
        }
    }
}
