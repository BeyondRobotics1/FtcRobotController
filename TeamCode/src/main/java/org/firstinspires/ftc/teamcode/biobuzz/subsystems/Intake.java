package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    public enum IntakeMode
    {
        IN,
        TRANSFER_ONLY,
        INTAKE_ONLY,
        OUT,
        ALL_OUT,
        SLOW_FEED,
        MEDIUM_FEED,
        FEED,
        IDLE
    }

    final private DcMotor intakeMotor;
    final private DcMotor transferMotor;
    private LinearOpMode mode;


    public Intake(HardwareMap hardwareMap, LinearOpMode linearOpMode)
    {
        this.mode = linearOpMode;
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotor.class, "transfer");

        //led = hardwareMap.get(Servo.class, "led");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Select power control while stopped, before collection or shooting starts. */
    public void usePowerControl() {
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Set the spinner to intake or outtake mode
     *      intakeMotor:    negative power - intake
     *                      positive power - outtake
     *      transferMotor:  negative power - outtake
     *                      positive power - intake
     *
     * @param intakeMode
     */
    public void setIntakeMode(org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode intakeMode)
    {
        if(intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.IN)
        {
            intake(0.9);//0.925
        }
        else if(intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.TRANSFER_ONLY)
        {
            intakeMotor.setPower(0);
            transferMotor.setPower(-0.9);//
        }
        else if(intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.INTAKE_ONLY)
        {
            intakeMotor.setPower(-0.9);
            transferMotor.setPower(0);
        }
        else if (intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.OUT) {

            intakeMotor.setPower(0.5);
            transferMotor.setPower(0);//-0.4
        }
        else if (intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.ALL_OUT) {

            intakeMotor.setPower(0.5);
            transferMotor.setPower(-0.5);//-0.4
        }
        else if (intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.FEED) {
            intake(0.65);//0.75
        }
        else if (intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.SLOW_FEED)
        {
            intake(0.55); //0.65
        }
        else if (intakeMode == org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.IntakeMode.MEDIUM_FEED)
        {
            intake(0.6);//
        }
        else {
            intakeMotor.setPower(0);
            transferMotor.setPower(0);
        }
    }

    //Power should be negative
    public void intake(double power)
    {
        double localPower = Math.abs(power);

        intakeMotor.setPower(-localPower);
        transferMotor.setPower(localPower);
    }

    public void intake(double intakePower,
                       double transferPower)
    {
        intakeMotor.setPower( -Math.abs(intakePower));
        transferMotor.setPower(Math.abs(transferPower));
    }

    //Power should be positive
    public void outtake(double intakePower, double transferPower)
    {
        intakeMotor.setPower(Math.abs(intakePower));
        transferMotor.setPower(-Math.abs(transferPower));
    }
}
