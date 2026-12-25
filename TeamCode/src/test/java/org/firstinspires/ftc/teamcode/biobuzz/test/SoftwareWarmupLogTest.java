package org.firstinspires.ftc.teamcode.biobuzz.test;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.List;

public final class SoftwareWarmupLogTest {
    public static void main(String[] args) throws IOException {
        check(SoftwareWarmupLog.validFeedforward(1.0, 1456, 2800));
        for (double f : new double[]{-0.5, Double.NaN, Double.POSITIVE_INFINITY, 2.0}) {
            check(!SoftwareWarmupLog.validFeedforward(f, 1456, 2800));
        }
        SoftwareWarmupLog log = new SoftwareWarmupLog("SOFTWARE", 1456, 2800, 0.9);
        check(Math.abs(log.feedforward - 0.468) < 1e-9);
        log.record(0, 0, 1, 4.5, 0, 0, 12, 2, 0, false);
        log.record(20000, 1380, 0.62, 4.5, 0.21, 0, 11.8, 3, 0, false);
        check(Double.isNaN(log.firstReadyMs) && log.lastPower == 0.62 && log.peakSpeed == 1380);
        File file = log.save(new File(System.getProperty("java.io.tmpdir")), "timeout");
        try {
            List<String> lines = Files.readAllLines(file.toPath());
            check(file.getName().startsWith("warmup-timeout-") && lines.size() == 3);
            check(lines.get(0).split(",").length == lines.get(2).split(",").length);
            check(lines.get(2).contains("1380.0,76.0,4.5,0.21,0.0,0.9,"));
            check(lines.get(2).endsWith(",0.62,11.8,3.0,0.0,false"));
        } finally {
            Files.delete(file.toPath());
        }
        System.out.println("Software warm-up log checks passed");
    }

    private static void check(boolean condition) {
        if (!condition) throw new AssertionError();
    }
}
