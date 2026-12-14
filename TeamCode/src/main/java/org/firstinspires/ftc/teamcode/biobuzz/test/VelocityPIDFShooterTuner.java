package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.VelocityPIDFShooter;

@Config
@TeleOp(name = "Velocity PIDF Shooter Tuner", group = "BioBuzz Test")
public class VelocityPIDFShooterTuner extends LinearOpMode {
    // Motor selection is read at INIT. Gains are loaded from that motor at INIT.
    public static volatile boolean TUNE_NECTAR = false;
    public static volatile double TARGET_TICKS_PER_SECOND = 1500.0;
    public static volatile double kP;
    public static volatile double kI;
    public static volatile double kD;
    public static volatile double kF;

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        String motorName = TUNE_NECTAR ? "nectarFlywheel" : "pollenFlywheel";
        VelocityPIDFShooter shooter = new VelocityPIDFShooter(
                hardwareMap, this, motorName, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        PIDFCoefficients originalGains = shooter.getPIDParameters();
        kP = originalGains.p;
        kI = originalGains.i;
        kD = originalGains.d;
        kF = originalGains.f;

        PIDFCoefficients appliedGains = originalGains;
        boolean gainsChanged = false;
        try {
            shooter.stop();
            dashboard.updateConfig();
            telemetry.addData("Selected motor", motorName);
            telemetry.addData("Starting Hub PIDF", originalGains);
            telemetry.addLine("Hold gamepad 1 right bumper after START to spin the flywheel.");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                double p = kP;
                double i = kI;
                double d = kD;
                double f = kF;
                double target = TARGET_TICKS_PER_SECOND;
                boolean validGains = Double.isFinite(p) && Double.isFinite(i)
                        && Double.isFinite(d) && Double.isFinite(f);
                boolean validTarget = Double.isFinite(target) && target >= 0.0;

                if (validGains && (p != appliedGains.p || i != appliedGains.i
                        || d != appliedGains.d || f != appliedGains.f)) {
                    gainsChanged = true;
                    appliedGains = new PIDFCoefficients(p, i, d, f);
                    shooter.setPIDParameters(appliedGains);
                }

                boolean runFlywheel = gamepad1.right_bumper && validGains && validTarget;
                if (runFlywheel) {
                    // Use the direct velocity API so a shooting-zone preset cannot replace the target.
                    shooter.setTargetVelocity(target);
                } else if (shooter.getTargetVelocity() != 0.0) {
                    shooter.stop();
                }

                double commanded = shooter.getTargetVelocity();
                double measured = shooter.getCurrentVelocity();
                telemetry.addData("Selected motor", motorName);
                telemetry.addData("Target velocity (ticks/s)", commanded);
                telemetry.addData("Measured velocity (ticks/s)", measured);
                telemetry.addData("Velocity error (ticks/s)", commanded - measured);
                telemetry.addData("Motor power", shooter.getAppliedPower());
                telemetry.addData("Current (A)", shooter.getCurrentAmps());
                telemetry.addData("Applied Hub PIDF", appliedGains);
                if (!validGains || !validTarget) {
                    telemetry.addLine("Enter finite PIDF gains and a finite, nonnegative target.");
                }
                telemetry.update();
                sleep(20);
            }
        } finally {
            try {
                shooter.stop();
            } finally {
                if (gainsChanged) {
                    shooter.setPIDParameters(originalGains);
                }
            }
        }
    }
}
