package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Beam 1 (shooter end) is bit zero. Nectar never counts toward a full pollen load. */
public final class PollenBeams {
    private final DigitalChannel[] beams = new DigitalChannel[4];

    public PollenBeams(HardwareMap hardware) {
        for (int i = 0; i < beams.length; i++) {
            beams[i] = hardware.get(DigitalChannel.class, "laserPollen" + (i + 1));
            beams[i].setMode(DigitalChannel.Mode.INPUT);
        }
    }

    public int readMask() {
        int mask = 0;
        for (int i = 0; i < beams.length; i++) {
            if (beams[i].getState()) mask |= 1 << i;
        }
        return mask;
    }
}
