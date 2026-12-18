package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

/** Standalone JVM regression test. Run main() without the FTC SDK or hardware. */
public final class FlywheelReadinessTest {
    private static final double TARGET = 1456;
    private final FlywheelReadiness wheel = new FlywheelReadiness(40, 0.15, 30);

    public static void main(String[] args) {
        FlywheelReadinessTest test = new FlywheelReadinessTest();
        test.rampAndOvershoot();
        test.intermediatePeak();
        test.noiseAndSpeedDrop();
        test.interruptedSampling();
        System.out.println("Flywheel readiness checks passed");
    }

    private void rampAndOvershoot() {
        wheel.reset();
        for (int ms = 0; ms <= 200; ms += 25) {
            check(ms, -40 + ms * 0.4, false);
        }
        check(225, 65, false);
        for (int ms = 250; ms <= 400; ms += 25) {
            check(ms, 40 - (ms - 250) * 0.4, false);
        }
        check(450, 0, false); // Window still spans +20 to -20 ticks/s.
        check(475, 0, true);
    }

    private void intermediatePeak() {
        wheel.reset();
        check(0, 0, false);
        check(60, 35, false);
        check(110, 0, false);
        check(150, 0, false);
        check(220, 0, false);
        check(260, 0, true);
    }

    private void noiseAndSpeedDrop() {
        wheel.reset();
        check(0, -15, false);
        check(50, 15, false);
        check(100, 2, false);
        check(149, 1, false);
        check(150, -5, true);
        check(160, -17, false);
        check(185, -100, false);
        check(200, 0, false);
        check(275, 0, false);
        check(350, 0, true);
    }

    private void interruptedSampling() {
        wheel.reset();
        check(0, 0, false);
        check(200, 0, false);
        check(275, 0, false);
        check(350, 0, true);
        check(450, 0, false);
        check(500, Double.NaN, false);
        check(575, 0, false);
        check(650, 0, false);
        check(725, 0, true);
        wheel.reset();
        check(750, 0, false);
    }

    private void check(long ms, double error, boolean expected) {
        wheel.update(ms * 1_000_000L, TARGET, TARGET + error);
        if (wheel.isReady() != expected) {
            throw new AssertionError("Expected ready=" + expected + " at " + ms
                    + " ms with spread " + wheel.getSpread());
        }
    }
}
