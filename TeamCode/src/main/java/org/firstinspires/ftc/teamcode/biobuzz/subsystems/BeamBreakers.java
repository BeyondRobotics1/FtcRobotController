package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;

public class BeamBreakers {
    public static double LED_OFF = 0;
    public static double LED_RED = 0.282;
    public static double LED_ORANGE = 0.333;
    public static double LED_YELLOW = 0.388;
    public static double LED_SAGE = 0.444;
    public static double LED_GREEN = 0.5;
    public static double LED_AZURE = 0.555;
    public static double LED_BLUE = 0.611;
    public static double LED_INDIGO = 0.666;
    public static double LED_VIOLET = 0.722;

    ArrayList<DigitalChannel> beamBreakers;
    DigitalChannel nectarBeamBreaker;

    Servo led;
    LinearOpMode mode;

    boolean isNectarDetected;

    public BeamBreakers(HardwareMap hardwareMap, LinearOpMode mode)
    {
        this.mode = mode;

        beamBreakers = new ArrayList<DigitalChannel>();

        beamBreakers.add(hardwareMap.get(DigitalChannel.class, "laserPollen1"));
        beamBreakers.add(hardwareMap.get(DigitalChannel.class, "laserPollen2"));
        beamBreakers.add(hardwareMap.get(DigitalChannel.class, "laserPollen3"));
        beamBreakers.add(hardwareMap.get(DigitalChannel.class, "laserPollen4"));
        nectarBeamBreaker = hardwareMap.get(DigitalChannel.class, "laserNectar");

        for(DigitalChannel d : beamBreakers)
        {
            if(d != null)
                d.setMode(DigitalChannel.Mode.INPUT);
        }

        if(nectarBeamBreaker != null)
            nectarBeamBreaker.setMode(DigitalChannel.Mode.INPUT);

        isNectarDetected = false;

        led = hardwareMap.get(Servo.class, "led");
    }

    //detect how many pollens/nectars in robot
    public int detect()
    {
        int count = 0;

        for(DigitalChannel d : beamBreakers)
        {
            if(d != null && d.getState())
                count++;
        }

        if(nectarBeamBreaker != null && nectarBeamBreaker.getState())
        {
            count++;
            isNectarDetected = true;
        }
        else
            isNectarDetected = false;

        if(count == 4)
        {
            led.setPosition(LED_GREEN);
        }
        else if (count == 3)
        {
            led.setPosition(LED_INDIGO);
        }
        else if (count == 2)
        {
            led.setPosition(LED_YELLOW);
        }
        else if (count == 1)
        {
            led.setPosition(LED_ORANGE);
        }
        else if (count > 4)
        {
            led.setPosition(LED_RED);
        }
        else
            led.setPosition(LED_OFF);

        return count;
    }

    public boolean isNectarDetected()
    {
        return isNectarDetected;
    }
}
