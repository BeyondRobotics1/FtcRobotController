package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Wedge Servo Test", group = "BioBuzz Test")
public class WedgeServoTest extends LinearOpMode {

    Servo servo;

    final double upPosition = 0.41;
    final double shufflePosition = 0.06;
    final double downPosition = 0.;

    @Override
    public void runOpMode()  throws InterruptedException {

        servo = hardwareMap.get(Servo.class, "wedge");
        servo.setDirection(Servo.Direction.REVERSE);

        telemetry.addData("gamepad1.a", "up." );
        telemetry.addData("gamepad1.b", "down" );
        telemetry.addData("gamepad1.x", "shuffle" );
        telemetry.addData("gamepad1.left_trigger", "set position" );
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (!isStopRequested() && opModeIsActive()) {
            if (gamepad1.a)
                servo.setPosition(upPosition);
            else if (gamepad1.b)
                servo.setPosition(downPosition);
            else if (gamepad1.x)
                servo.setPosition(shufflePosition);
            else {
                servo.setPosition(Math.abs(gamepad1.left_trigger));
            }

            telemetry.addData("Wedge servo position", servo.getPosition());

            telemetry.update();
        }
    }

}
