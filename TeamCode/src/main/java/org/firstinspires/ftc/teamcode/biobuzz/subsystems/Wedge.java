package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Wedge {
    Servo wedge;

    public static final double upPosition = 0.41;
    public static final double shufflePosition = 0.06;
    public  static final double downPosition = 0;

    public Wedge(HardwareMap hardwareMap){
        wedge = hardwareMap.get(Servo.class, "wedge");
        wedge.setDirection(Servo.Direction.REVERSE);
    }

    public void down(){
        wedge.setPosition(downPosition);
    }
    public void up(){
        wedge.setPosition(upPosition);
    }
    public void shuffle() {wedge.setPosition(shufflePosition);}
}
