package org.firstinspires.ftc.teamcode.biobuzz.test;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/** Software control samples from spin start until feed, timeout or abort. */
final class SoftwareWarmupLog {
    private final StringBuilder rows = new StringBuilder(256 * 1024);
    private final String controller;
    private final double target;
    final double f;
    final double feedforward;
    double lastSpeed;
    double lastPower;
    double peakSpeed;
    double firstReadyMs = Double.NaN;

    SoftwareWarmupLog(String controller, double target, double maxSpeed, double f) {
        this.controller = controller;
        this.target = target;
        this.f = f;
        feedforward = f * target / maxSpeed;
    }

    static boolean validFeedforward(double f, double target, double maxSpeed) {
        return Double.isFinite(f) && f >= 0 && f * target < maxSpeed;
    }

    void record(double ms, double speed, double command, double p, double i, double d,
                double volts, double amps, double spread, boolean ready) {
        lastSpeed = speed;
        lastPower = command;
        peakSpeed = Math.max(peakSpeed, speed);
        if (ready && Double.isNaN(firstReadyMs)) firstReadyMs = ms;
        rows.append(controller).append(',').append(ms).append(',').append(target).append(',')
                .append(speed).append(',').append(target - speed).append(',')
                .append(p).append(',').append(i).append(',').append(d).append(',').append(f).append(',')
                .append(feedforward).append(',').append(command).append(',').append(volts).append(',')
                .append(amps).append(',').append(spread).append(',').append(ready).append('\n');
    }

    File save(File directory, String outcome) throws IOException {
        if (!directory.isDirectory() && !directory.mkdirs()) {
            throw new IOException("Cannot create " + directory);
        }
        File file = File.createTempFile("warmup-" + outcome + "-", ".csv", directory);
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
            writer.write("controller,ms,target_tps,velocity_tps,error_tps,p,i,d,f,feedforward,"
                    + "software_power,volts,amps,in_band_spread_tps,strict_ready\n");
            writer.write(rows.toString());
        }
        return file;
    }
}
