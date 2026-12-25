package org.firstinspires.ftc.teamcode.biobuzz.test;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.RevFeedCompensation;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/** Buffer one burst in memory. Write to disk only after the motors stop. */
final class RecoveryLog {
    private final String setup;
    private final FeedSettings feed;
    private final StringBuilder rows = new StringBuilder(192 * 1024);

    RecoveryLog(String controller, FeedSettings feed, double target, double threshold,
                double p, double i, double d, double f) {
        this.feed = feed;
        setup = controller + ",FEED," + target + "," + threshold + ","
                + p + "," + i + "," + d + "," + f + "," + feed.encoder + ","
                + RecoveryMetrics.MIN_INTERVAL_MS + "," + RecoveryMetrics.FALL_WINDOW_MS + ","
                + RecoveryMetrics.REARM_RISE + ",";
    }

    void record(double ms, double velocity, int beams, double voltage, double amps, double transferAmps,
                boolean ready, RecoveryTrial trial, double softwarePower, double requested) {
        BurstMetrics b = trial.burst;
        RevFeedCompensation rev = trial.rev;
        int offset = rev == null ? 0 : rev.offset;
        boolean active = rev != null && requested > trial.metrics.target;
        rows.append(setup).append(ms).append(',').append(velocity).append(',')
                .append(beams).append(',').append(voltage).append(',').append(amps).append(',')
                .append(ready).append(',').append(trial.feeding()).append(',')
                .append(trial.assisting).append(',').append(trial.metrics.count).append(',')
                .append(softwarePower).append(',').append(b.feederTicksPerSecond).append(',')
                .append(BurstMetrics.surfaceMmPerSecond(b.feederTicksPerSecond)).append(',')
                .append(b.peakFeederTicksPerSecond).append(',').append(b.intervalMs).append(',')
                .append(b.meanIntervalMs()).append(',').append(b.maxGapMs).append(',')
                .append(b.startSpeed).append(',').append(b.minimum).append(',')
                .append(b.speedLoss()).append(',').append(b.deficitTicks).append(',')
                .append(trial.feedEndMs).append(',').append(b.postFeed95Ms).append(',')
                .append(b.postFeed98Ms).append(',').append(b.postFeedReadyMs).append(',')
                .append(offset).append(',').append(active).append(',')
                .append(requested).append(',')
                .append(rev == null ? Double.NaN : rev.clearMs).append(',')
                .append(rev == null ? Double.NaN : rev.clearSpeed).append(',')
                .append(rev == null ? Double.NaN : rev.peakAfterClear).append(',')
                .append(rev == null ? "NONE" : rev.mode.name()).append(',')
                .append(rev != null && rev.mode == RevFeedCompensation.Mode.TIMED ? rev.delayMs : 0).append(',')
                .append(offset == 0 ? 0 : rev.durationMs).append(',')
                .append(feed.intakePercent).append(',')
                .append(feed.mode == FeedSettings.Mode.VELOCITY ? "NaN" : Integer.toString(feed.transferPercent)).append(',')
                .append(transferAmps).append(',').append(b.peakTransferAmps).append(',')
                .append(b.beam1ClearMs).append(',').append(b.beam1ClearSpeed).append(',')
                .append(feed.mode).append(',')
                .append(feed.mode == FeedSettings.Mode.VELOCITY ? Integer.toString(feed.targetTps) : "NaN").append(',')
                .append(b.transferErrorTps).append(',').append(b.transfer90Ms).append(',')
                .append(feed.mode == FeedSettings.Mode.VOLTAGE_COMPENSATED ? FeedSettings.REFERENCE_VOLTS : Double.NaN).append(',')
                .append(trial.feeding() ? b.transferControlVolts : Double.NaN).append(',')
                .append(trial.feeding() ? b.transferPowerPercent : 0.0).append(',')
                .append(b.voltageFallback).append('\n');
    }

    File save(File directory, boolean aborted) throws IOException {
        if (!directory.isDirectory() && !directory.mkdirs()) {
            throw new IOException("Cannot create " + directory);
        }
        File file = File.createTempFile("pollen-" + System.currentTimeMillis()
                + (aborted ? "-aborted-" : "-"), ".csv", directory);
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
            writer.write("controller,feed,target_tps,drop_threshold_tps,p,i,d,f,feeder_motor,"
                    + "min_interval_ms,fall_window_ms,rearm_tps,ms,velocity_tps,"
                    + "pollen_beam_mask,volts,amps,strict_ready,feeding,assist,estimated_dips,software_power,"
                    + "feeder_tps,wheel_mm_s,peak_feeder_tps,loop_ms,mean_loop_ms,max_gap_ms,"
                    + "burst_start_tps,burst_min_tps,burst_loss_tps,deficit_ticks,feed_end_ms,"
                    + "post_feed_95_ms,post_feed_98_ms,post_feed_strict_ms,"
                    + "rev_offset_tps,rev_offset_active,requested_tps,all_clear_ms,"
                    + "all_clear_tps,peak_after_clear_tps,rev_mode,rev_delay_ms,rev_duration_ms,"
                    + "intake_power_percent,transfer_power_percent,transfer_amps,peak_transfer_amps,"
                    + "beam1_clear_ms,beam1_clear_tps,feed_mode,transfer_target_tps,"
                    + "transfer_error_tps,transfer_90_ms,transfer_reference_volts,transfer_control_volts,"
                    + "transfer_command_percent,voltage_fallback_seen\n");
            writer.write(rows.toString());
        }
        return file;
    }
}
