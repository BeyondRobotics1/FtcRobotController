package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import java.util.ArrayList;
import java.util.Set;

@TeleOp(name = "Beam Breakers Test", group = "BioBuzz Test")
public class BeamBreakerTest extends LinearOpMode {

    ArrayList<DigitalChannel> beamBreakers;
    DigitalChannel nectarBeamBreaker;

    @Override
    public void runOpMode() {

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

        // Wait for the driver to press PLAY
        waitForStart();

        // Loop while the OpMode is active
        while (opModeIsActive()) {
            for(DigitalChannel d : beamBreakers) {
                if (d != null)
                {
                    boolean stateHigh = d.getState();

                    Set<String> names = hardwareMap.getNamesOf(d);

                    telemetry.addData(names.iterator().next() + " Raw (HIGH/LOW)", stateHigh);
                }
                else
                    telemetry.addLine("Digital Channel is null");
            }

//            // Read the sensor state (true = HIGH, false = LOW)
//            boolean stateHigh = laserNectar.getState();
//
//            // Active-HIGH: HIGH means an object is detected
//            boolean detected = stateHigh;
//
//            // Display detection state
//            if (detected) {
//                telemetry.addLine("Object detected!");
//            } else {
//                telemetry.addLine("No object detected");
//            }
//
//            // Display the raw HIGH/LOW signal for reference
//            telemetry.addData("Raw (HIGH/LOW)", stateHigh);
            telemetry.update();
        }
    }

}
