package org.firstinspires.ftc.teamcode.biobuzz.test;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.List;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation;

import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation.Mode.BASELINE;
import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation.Mode.BEAM;
import static org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation.Mode.TIMED;

/** Standalone synthetic encoder traces, no FTC hardware required. */
public final class RecoveryTrialTest {
    public static void main(String[] args) throws IOException {
        fourHits();
        revCompensation();
        timedCompensation();
        rapidHits();
        mergedBurst();
        noiseAndOverlap();
        assistAndLimits();
        feedSettingsAndCurrent();
        logRoundTrip();
        velocityLog();
        compensatedLog();
        System.out.println("Shooter recovery checks passed");
    }

    private static void revCompensation() {
        // Beam changes and speeds from the three normal four-pollen REV logs.
        int[][] traces = {{316, 1380, 376, 1340, 511, 595}, {262, 1400, 359, 1360, 478, 597},
                {259, 1400, 379, 1340, 506, 587}};
        for (int[] row : traces) {
            for (int offset : new int[]{0, 60}) {
                RevFeedCompensation c = new RevFeedCompensation(1456, offset == 0 ? BASELINE : BEAM,
                        60, 200, 400);
                check(c.update(0, 15, 1460, true) == 1456, "unchanged start");
                check(c.update(row[0], 7, row[1], true) == 1456, "unchanged early feed");
                check(c.update(row[2], 3, row[3], true) == 1456 + offset, "start with two beams");
                check(c.update(row[4], 1, 1320, true) == 1456 + offset, "hold while last beam active");
                check(c.update(row[5], 0, 1320, true) == 1456, "restore at clearance");
                check(c.clearMs == row[5] && c.clearSpeed == 1320, "clearance reference");
                c.update(700, 0, 1400, true);
                check(c.peakAfterClear == 1400, "overshoot tracking");
                check(c.update(710, 3, 1300, true) == 1456 && Double.isNaN(c.clearMs),
                        "beam bounce cannot retrigger");
            }
        }
        for (int reason = 0; reason < 3; reason++) {
            RevFeedCompensation c = new RevFeedCompensation(1456, BEAM, 60, 200, 400);
            c.update(0, 15, 1460, true);
            check(c.update(300, 3, 1440, true) == 1456, "no increase near target");
            check(c.update(320, 3, 1340, true) == 1516, "below band");
            double end = reason == 0 ? 620 : 340;
            check(c.update(end, 3, reason == 1 ? 1460 : 1340, reason != 2) == 1456
                    && c.endMs == end, "timeout, recovery or release");
            check(c.update(end + 10, 3, 1320, true) == 1456, "one pulse only");
        }
        RevFeedCompensation partial = new RevFeedCompensation(1456, BEAM, 60, 200, 400);
        partial.update(0, 7, 1460, true);
        check(partial.update(300, 3, 1340, true) == 1456, "partial load");
    }

    private static void timedCompensation() {
        for (int offset : new int[]{60, 100}) {
            RevFeedCompensation c = new RevFeedCompensation(1456, TIMED, offset, 200, 400);
            check(c.update(0, 15, 1460, true) == 1456, "start nominal");
            check(c.update(199, 15, 1400, true) == 1456, "respect delay");
            check(c.update(205, 15, 1400, true) == 1456 + offset, "first sample in window");
            check(c.update(360, 11, 1340, true) == 1456 + offset, "no beam 3 prerequisite");
            check(c.update(485, 9, 1320, true) == 1456 + offset, "keep command");
            check(c.update(599, 8, 1320, true) == 1456 + offset, "intake beam still occupied");
            check(c.update(600, 8, 1320, true) == 1456 && c.endMs == 600, "fixed end");
        }
        for (int reason = 0; reason < 4; reason++) {
            RevFeedCompensation c = new RevFeedCompensation(1456, TIMED, 100, 200, 400);
            c.update(0, 15, 1460, true);
            check(c.update(200, 15, 1440, true) == 1556, "inclusive start");
            double speed = reason == 2 ? 1560 : reason == 3 ? 0 : 1340;
            check(c.update(250, reason == 0 ? 0 : 11, speed, reason != 1) == 1456,
                    "clear, release, speed limit or loss of motion");
            check(c.update(300, 11, 1340, true) == 1456, "no repeat");
        }
        check(!new RevFeedCompensation(1456, TIMED, 101, 200, 400).valid(), "offset cap");
        check(!new RevFeedCompensation(1456, TIMED, 100, -1, 400).valid(), "bad delay");
        check(!new RevFeedCompensation(1456, TIMED, 100, 200, 501).valid(), "duration cap");
        check(!new RevFeedCompensation(1456, TIMED, 100, Integer.MAX_VALUE, 400).valid(), "overflow");
    }

    private static void rapidHits() {
        RecoveryTrial t = new RecoveryTrial(1456, RecoveryMetrics.DEFAULT_DROP_TICKS_PER_SECOND, false);
        // Exactly 60 ticks/s of loss in 40 ms, then a 20 ticks/s rebound between shots.
        int[] times = {0, 40, 50, 65, 75, 90, 100, 115};
        int[] speed = {1460, 1400, 1420, 1360, 1380, 1320, 1340, 1280};
        for (int i = 0; i < times.length; i++) {
            t.sample(times[i], true, speed[i], 12, 2, -1680);
        }
        check(t.metrics.count == 4 && t.metrics.dips[3].intervalMs == 25, "resolve rapid shots");
        check(t.burst.minimum == 1280 && t.burst.speedLoss() == 180, "burst loss");
        check(t.burst.peakFeederTicksPerSecond == 1680, "motor direction");
        check(Math.abs(BurstMetrics.surfaceMmPerSecond(-1680) - 640 * Math.PI) < 1e-6,
                "28 ticks/rev at 3:1 with 32 mm wheel");
        t.sample(125, true, 1300, 12, 2, 1680);
        t.sample(139, true, 1200, 12, 2, 1680);
        check(!t.metrics.extraDip, "ignore dip only 24 ms later");
        t.sample(145, true, 1100, 12, 2, 1680);
        check(t.metrics.extraDip && t.burst.minimum == 1100, "continue recording after fourth dip");

        RecoveryMetrics m = new RecoveryMetrics(1456, RecoveryMetrics.DEFAULT_DROP_TICKS_PER_SECOND);
        m.sample(0, 1460, 12, 1);
        m.sample(41, 1380, 12, 1);
        m.sample(50, 1340, 12, 1);
        check(m.count == 0, "reject stale peak and sub-threshold fall");
    }

    private static void mergedBurst() {
        RecoveryTrial t = new RecoveryTrial(1000, 60, false);
        t.sample(0, true, 1000, 12, 1, 0);
        t.sample(10, true, 900, 12, 2, 0);
        t.sample(30, true, 800, 12, 2, 0);
        t.sample(60, false, 700, 12, 3, 0);
        BurstMetrics b = t.burst;
        check(t.metrics.count == 1 && b.minimum == 700 && b.speedLoss() == 300, "merged dips");
        check(b.deficitTicks == 11 && b.meanIntervalMs() == 20 && b.maxGapMs == 30,
                "time-weighted deficit and loop timing");
        check(Double.isNaN(b.peakFeederTicksPerSecond), "no feeder encoder motion");
        t.sample(80, false, 960, 12, 2, 2000);
        t.sample(90, false, 990, 12, 2, 2000);
        check(b.postFeed95Ms == 20 && b.postFeed98Ms == 30, "post-feed crossings");
        t.sample(100, false, 640, 12, 2, 0);
        check(Double.isNaN(b.postFeed95Ms) && Double.isNaN(b.postFeed98Ms), "late hit");
        t.sample(130, false, 970, 12, 2, 0);
        t.sample(150, false, 1000, 12, 2, 0);
        b.recordReadiness(310, t.feedEndMs, true);
        check(b.postFeed95Ms == 70 && b.postFeed98Ms == 90 && b.postFeedReadyMs == 250,
                "recovery relative to feed stop");
        check(b.minimum == 700 && b.deficitTicks == 11 && Double.isNaN(b.peakFeederTicksPerSecond),
                "tail cannot change loaded measurements");
    }

    private static void fourHits() {
        RecoveryTrial t = new RecoveryTrial(1456, 100, false);
        int[] trace = {1460, 1440, 1300, 1240, 1340, 1400, 1440,
                1300, 1200, 1280, 1360, 1380,
                1220, 1160, 1240, 1300, 1340,
                1200, 1120, 1240, 1300, 1380, 1400, 1440};
        for (int i = 0; i < trace.length; i++) {
            t.sample(i * 20, i < 19, trace[i], i == 12 ? 11.4 : 12.5, i == 4 ? 5.5 : 3, Double.NaN);
            check(!t.assisting, "baseline must never boost");
        }
        RecoveryMetrics m = t.metrics;
        check(m.count == 4 && !m.extraDip, "four distinct dips");
        check(m.dips[0].preSpeed == 1460 && m.dips[0].minimum == 1240, "first peak and trough");
        check(m.dips[0].to95Ms == 40 && m.dips[0].to98Ms == 60, "first recovery");
        check(Double.isNaN(m.dips[1].to95Ms) && Double.isNaN(m.dips[2].to98Ms),
                "late recovery belongs only to the last dip");
        check(m.dips[3].preSpeed == 1340 && m.dips[3].minimum == 1120, "fourth deficit");
        check(m.dips[3].intervalMs == 100 && m.dips[3].to95Ms == 80 && m.dips[3].to98Ms == 100,
                "recovery after release");
        check(m.minVoltage == 11.4 && m.peakAmps == 5.5 && t.burst.maxGapMs == 20, "electrical samples");
        t.sample(480, true, 1280, Double.NaN, Double.NaN, Double.NaN);
        check(m.extraDip && m.count == 4 && m.dips[3].minimum == 1120, "extra dip flagged");
        check(!t.feeding() && !t.finished(1379) && t.finished(1380), "one tail per trial");
    }

    private static void noiseAndOverlap() {
        RecoveryMetrics m = new RecoveryMetrics(1456, 100);
        m.sample(0, 1480, 12, 1);
        m.sample(55, 1460, 12, 1);
        m.sample(90, 1300, 12, 1);
        check(m.count == 1 && m.dips[0].preSpeed == 1460, "aged peak leaves recent peak intact");

        RecoveryTrial t = new RecoveryTrial(1456, 100, true);
        t.sample(0, true, 1460, 0, Double.NaN, Double.NaN);
        t.sample(10, true, 1400, Double.NaN, Double.NaN, Double.NaN);
        t.sample(25, true, 1440, Double.NaN, Double.NaN, Double.NaN);
        t.sample(160, true, 1260, Double.NaN, Double.NaN, Double.NaN);
        check(t.metrics.count == 0 && t.burst.maxGapMs == 135, "ignore noise and gaps");
        t.sample(175, true, 1460, 12, 1, Double.NaN);
        t.sample(190, true, 1320, 12, 1, Double.NaN);
        check(!t.assisting, "above 90 percent");
        t.sample(205, true, 1280, 12, 2, Double.NaN);
        check(t.assisting, "fall crosses 90 percent after detection");
        t.sample(230, true, 1280, 12, 2, Double.NaN);
        t.sample(265, true, 1120, 12, 2, Double.NaN);
        check(t.metrics.count == 1, "no new estimate without a rebound");
        t.sample(285, true, Double.NaN, 12, 2, Double.NaN);
        check(!t.assisting, "bad encoder ends assist");
    }

    private static void assistAndLimits() {
        RecoveryTrial t = new RecoveryTrial(1456, 100, true);
        t.sample(0, true, 1460, 12, 1, Double.NaN);
        t.sample(30, true, 1280, 12, 2, Double.NaN);
        check(t.assisting && t.assistCount == 1, "enter assist");
        t.sample(60, true, 1380, 12, 2, Double.NaN);
        check(t.assisting, "hysteresis");
        t.sample(90, true, 1400, 12, 2, Double.NaN);
        check(!t.assisting, "stop at 96 percent");
        t.sample(130, true, 1200, 12, 2, Double.NaN);
        check(t.assisting && t.assistCount == 2, "second assist");
        t.sample(200, true, 1240, 12, 2, Double.NaN);
        t.sample(260, true, 1360, 12, 2, Double.NaN);
        t.sample(280, true, 1200, 12, 2, Double.NaN);
        check(t.metrics.count == 3 && t.assisting, "third dip overlaps second assist");
        t.sample(340, true, 1200, 12, 2, Double.NaN);
        t.sample(350, true, 1200, 12, 2, Double.NaN);
        check(!t.assisting && t.assistTimeouts == 1, "bounded power, no repeated assist");
        t.sample(1999, true, 1460, 12, 1, Double.NaN);
        check(t.feeding(), "held feed");
        t.sample(2000, true, 1460, 12, 1, Double.NaN);
        check(!t.feeding() && t.finished(3000), "feed timeout");
    }

    private static void feedSettingsAndCurrent() {
        for (int[] pair : new int[][]{{65, 65}, {65, 75}, {65, 85}, {85, 85}, {0, 100}}) {
            FeedSettings feed = new FeedSettings(FeedSettings.Mode.POWER, pair[0], pair[1], 0, true);
            check(feed.encoder.equals("intake"), "power mode respects encoder selection");
            check(feed.valid() && feed.intakePower() == pair[0] / 100.0
                    && feed.transferPower(11) == pair[1] / 100.0, "independent feed commands");
        }
        FeedSettings.Mode mode = FeedSettings.Mode.POWER.next();
        check(mode == FeedSettings.Mode.VOLTAGE_COMPENSATED && mode.next() == FeedSettings.Mode.VELOCITY
                && mode.next().next() == FeedSettings.Mode.POWER, "gamepad feed selection cycle");
        FeedSettings compensated = new FeedSettings(mode, 65, 75, 0, true);
        check(compensated.valid() && compensated.encoder.equals("intake")
                && compensated.transferPower(12) == 0.75, "reference voltage and encoder");
        for (double v : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            check(compensated.transferPower(v) == 0.75, "invalid voltage uses nominal power");
        }
        for (int base : new int[]{0, 64, 86, 100}) {
            check(!new FeedSettings(mode, 65, base, 0, false).valid(), "invalid compensation base");
        }
        for (int[] pair : new int[][]{{-1, 65}, {65, -1}, {101, 65}, {65, 101}}) {
            check(!new FeedSettings(FeedSettings.Mode.POWER, pair[0], pair[1], 0, false).valid(),
                    "reject invalid percentage");
        }
        for (int target : new int[]{-1, 0, 2801}) {
            check(!new FeedSettings(FeedSettings.Mode.VELOCITY, 65, 75, target, false).valid(),
                    "reject invalid transfer target");
        }
        FeedSettings velocity = new FeedSettings(FeedSettings.Mode.VELOCITY, 65, 101, 1400, true);
        check(velocity.valid() && velocity.encoder.equals("transfer"), "velocity always uses transfer");
        BurstMetrics b = new BurstMetrics(1456);
        b.recordTransferVelocity(0, 0, 1400, true);
        b.recordTransferVelocity(100, 1240, 1400, true);
        check(Double.isNaN(b.transfer90Ms) && b.transferErrorTps == 160, "before 90 percent");
        b.recordTransferVelocity(125, 1260, 1400, true);
        b.recordTransferVelocity(200, 1420, 1400, true);
        check(b.transfer90Ms == 125 && b.transferErrorTps == -20, "first crossing and overspeed");
        b.recordTransferVelocity(800, 1000, 1400, false);
        check(b.transfer90Ms == 125 && Double.isNaN(b.transferErrorTps), "ignore coasting");
        b.recordTransferCurrent(Double.NaN, true);
        b.recordTransferCurrent(-1, true);
        check(Double.isNaN(b.peakTransferAmps), "unavailable transfer current");
        b.recordTransferCurrent(2.5, true);
        b.recordTransferCurrent(1.3, true);
        b.recordTransferCurrent(4, false);
        check(b.peakTransferAmps == 2.5 && b.transferAmps == 4, "exclude recovery from transfer peak");
        b.recordBeam1(0, 0, 1460);
        check(Double.isNaN(b.beam1ClearMs), "no false clearance on empty channel");
        b.recordBeam1(50, 15, 1460);
        b.recordBeam1(400, 8, 1360);
        b.recordBeam1(410, 9, 1340);
        check(Double.isNaN(b.beam1ClearMs), "clearance invalidated on re-entry");
        b.recordBeam1(580, 8, 1320);
        b.recordBeam1(850, 0, 1380);
        check(b.beam1ClearMs == 580 && b.beam1ClearSpeed == 1320, "beam 1 independent of beam 4");
    }

    private static void logRoundTrip() throws IOException {
        RecoveryTrial t = new RecoveryTrial(1456, 100, false);
        RecoveryLog log = new RecoveryLog("REV", new FeedSettings(FeedSettings.Mode.POWER, 65, 85, 1400, false),
                1456, 100, 10, 4, 10, 17);
        t.rev = new RevFeedCompensation(1456, TIMED, 60, 200, 400);
        t.rev.update(0, 15, 1460, true);
        t.sample(0, true, 1460, 12, 1, -1680);
        t.burst.recordBeam1(0, 15, 1460);
        t.burst.recordTransferPower(0.85, 12, FeedSettings.Mode.POWER);
        log.record(0, 1460, 15, 12, 1, Double.NaN, true, t, Double.NaN, 1456);
        t.sample(360, true, 1340, 12, 3, 1200);
        t.rev.update(360, 8, 1340, true);
        t.burst.recordBeam1(360, 8, 1340);
        t.burst.recordTransferCurrent(2.5, true);
        log.record(360, 1340, 8, 12, 3, 2.5, false, t, Double.NaN, 1516);
        File file = log.save(new File(System.getProperty("java.io.tmpdir")), true);
        try {
            List<String> lines = Files.readAllLines(file.toPath());
            check(file.getName().contains("aborted") && lines.size() == 3, "partial file");
            check(lines.get(0).split(",").length == lines.get(1).split(",").length, "CSV columns");
            check(lines.get(1).contains("1460.0,15,12.0,1.0,true,true,false,0"), "CSV telemetry");
            List<String> columns = java.util.Arrays.asList(lines.get(0).split(","));
            String[] row = lines.get(1).split(",");
            String[] active = lines.get(2).split(",");
            check(row[columns.indexOf("transfer_amps")].equals("NaN")
                    && active[columns.indexOf("feed_mode")].equals("POWER")
                    && active[columns.indexOf("transfer_target_tps")].equals("NaN")
                    && active[columns.indexOf("transfer_amps")].equals("2.5")
                    && active[columns.indexOf("peak_transfer_amps")].equals("2.5")
                    && active[columns.indexOf("amps")].equals("3.0")
                    && active[columns.indexOf("intake_power_percent")].equals("65")
                    && active[columns.indexOf("transfer_power_percent")].equals("85")
                    && active[columns.indexOf("transfer_command_percent")].equals("85.0")
                    && active[columns.indexOf("transfer_control_volts")].equals("NaN")
                    && active[columns.indexOf("beam1_clear_ms")].equals("360.0")
                    && active[columns.indexOf("beam1_clear_tps")].equals("1340.0"), "feed CSV");
            check(active[columns.indexOf("requested_tps")].equals("1516.0")
                    && active[columns.indexOf("rev_mode")].equals("TIMED")
                    && active[columns.indexOf("rev_delay_ms")].equals("200")
                    && active[columns.indexOf("rev_duration_ms")].equals("400")
                    && active[columns.indexOf("target_tps")].equals("1456.0")
                    && active[columns.indexOf("rev_offset_active")].equals("true"), "offset CSV");
            check(row[columns.indexOf("feeder_motor")].equals("transfer")
                    && row[columns.indexOf("feeder_tps")].equals("1680.0")
                    && row[columns.indexOf("burst_min_tps")].equals("1460.0")
                    && row[columns.indexOf("post_feed_98_ms")].equals("NaN"), "burst CSV");
        } finally {
            Files.delete(file.toPath());
        }
    }

    private static void velocityLog() throws IOException {
        RecoveryTrial trial = new RecoveryTrial(1456, 60, false);
        FeedSettings settings = new FeedSettings(FeedSettings.Mode.VELOCITY, 65, 75, 1400, true);
        RecoveryLog log = new RecoveryLog("REV", settings, 1456, 60, 10, 4, 10, 17);
        trial.sample(200, true, 1420, 12, 3, 1380);
        trial.burst.recordTransferVelocity(200, 1380, settings.targetTps, true);
        log.record(200, 1420, 15, 12, 3, 2, false, trial, Double.NaN, 1556);
        File file = log.save(new File(System.getProperty("java.io.tmpdir")), false);
        try {
            List<String> lines = Files.readAllLines(file.toPath());
            List<String> columns = java.util.Arrays.asList(lines.get(0).split(","));
            String[] row = lines.get(1).split(",");
            check(row.length == columns.size() && row[columns.indexOf("feed_mode")].equals("VELOCITY")
                    && row[columns.indexOf("feeder_motor")].equals("transfer")
                    && row[columns.indexOf("transfer_power_percent")].equals("NaN")
                    && row[columns.indexOf("transfer_command_percent")].equals("NaN")
                    && row[columns.indexOf("transfer_target_tps")].equals("1400")
                    && row[columns.indexOf("feeder_tps")].equals("1380.0")
                    && row[columns.indexOf("transfer_error_tps")].equals("20.0")
                    && row[columns.indexOf("transfer_90_ms")].equals("200.0"), "velocity CSV");
        } finally {
            Files.delete(file.toPath());
        }
    }

    private static void compensatedLog() throws IOException {
        FeedSettings feed = new FeedSettings(FeedSettings.Mode.VOLTAGE_COMPENSATED, 65, 75, 0, false);
        RecoveryTrial trial = new RecoveryTrial(1456, 100, false);
        RecoveryLog log = new RecoveryLog("REV", feed, 1456, 100, 10, 4, 10, 17);
        for (int ms : new int[]{0, 10, 40, 80, 120}) {
            double volts = ms == 0 ? 11.25 : ms == 40 ? 12.5 : Double.NaN;
            trial.sample(ms, ms < 120, 1440, volts, 2, 1300);
            if (trial.feeding() && ms % 40 == 0) {
                trial.burst.recordTransferPower(feed.transferPower(volts), volts, feed.mode);
            }
            log.record(ms, 1440, 15, volts, 2, 1, true, trial, Double.NaN, 1456);
        }
        check(trial.burst.minTransferPercent == 72 && trial.burst.maxTransferPercent == 80,
                "power range excludes stop");
        File file = log.save(new File(System.getProperty("java.io.tmpdir")), false);
        try {
            List<String> lines = Files.readAllLines(file.toPath());
            List<String> columns = java.util.Arrays.asList(lines.get(0).split(","));
            String[] held = lines.get(2).split(",");
            check(held.length == columns.size() && held[columns.indexOf("feed_mode")].equals("VOLTAGE_COMPENSATED")
                    && held[columns.indexOf("transfer_power_percent")].equals("75")
                    && held[columns.indexOf("transfer_reference_volts")].equals("12.0")
                    && held[columns.indexOf("transfer_control_volts")].equals("11.25")
                    && held[columns.indexOf("voltage_fallback_seen")].equals("false"), "held voltage CSV");
            int command = columns.indexOf("transfer_command_percent");
            check(held[command].equals("80.0") && lines.get(3).split(",")[command].equals("72.0")
                    && lines.get(4).split(",")[command].equals("75.0")
                    && lines.get(5).split(",")[command].equals("0.0")
                    && lines.get(5).split(",")[columns.indexOf("voltage_fallback_seen")].equals("true"),
                    "voltage updates, fallback and recovery CSV");
        } finally {
            Files.delete(file.toPath());
        }
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
}
