package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;

/** Owns run-mode changes only during the recovery test. Leaves the Hub's PIDF gains intact. */
final class RecoveryFeeder {
    private static final int NO_MOTION_MS = 250;
    private final Intake intake;
    private final DcMotor intakeMotor;
    private final DcMotor transfer;
    private final DcMotorEx transferEx;
    private final DcMotor.RunMode intakeMode;
    private final DcMotor.RunMode transferMode;
    private FeedSettings settings;
    private DcMotorEx encoder;
    private double lastMotionMs;
    private double commandedPower;

    RecoveryFeeder(HardwareMap hardware, Intake intake) {
        this.intake = intake;
        intakeMotor = hardware.get(DcMotor.class, "intake");
        transfer = hardware.get(DcMotor.class, "transfer");
        transferEx = transfer instanceof DcMotorEx ? (DcMotorEx) transfer : null;
        intakeMode = intakeMotor.getMode();
        transferMode = transfer.getMode();
    }

    void initialize() {
        intake.usePowerControl();
    }

    /** Switch while stopped, before warm-up, so the mode change cannot delay the burst. */
    boolean prepare(FeedSettings next) {
        if (!next.valid() || (next.mode == FeedSettings.Mode.VELOCITY && transferEx == null)) {
            return false;
        }
        settings = next;
        encoder = "transfer".equals(next.encoder) ? transferEx
                : intakeMotor instanceof DcMotorEx ? (DcMotorEx) intakeMotor : null;
        if (next.mode == FeedSettings.Mode.VELOCITY) {
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        return true;
    }

    void start(double volts) {
        lastMotionMs = 0;
        if (settings.mode == FeedSettings.Mode.VELOCITY) {
            commandedPower = Double.NaN;
            intakeMotor.setPower(-settings.intakePower());
            transferEx.setVelocity(settings.targetTps);
        } else {
            commandedPower = settings.transferPower(volts);
            intake.intake(settings.intakePower(), commandedPower);
        }
    }

    void updateVoltage(double volts) {
        if (settings == null || settings.mode != FeedSettings.Mode.VOLTAGE_COMPENSATED) return;
        commandedPower = settings.transferPower(volts);
        transfer.setPower(commandedPower);
    }

    double commandedPower() {
        return commandedPower;
    }

    double velocity() {
        return encoder == null ? Double.NaN : encoder.getVelocity();
    }

    double currentAmps() {
        return transferEx == null ? Double.NaN : transferEx.getCurrent(CurrentUnit.AMPS);
    }

    boolean feedbackLost(double ms, double velocity) {
        if (settings.mode != FeedSettings.Mode.VELOCITY) return false;
        if (!Double.isFinite(velocity)) return true;
        if (velocity > 0) lastMotionMs = ms;
        return ms - lastMotionMs >= NO_MOTION_MS;
    }

    void stop() {
        try {
            if (settings != null && settings.mode == FeedSettings.Mode.VELOCITY) {
                transferEx.setVelocity(0);
            }
        } finally {
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
            commandedPower = 0;
            if (settings != null && settings.mode == FeedSettings.Mode.VELOCITY) {
                transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            settings = null;
        }
    }

    void restoreModes() {
        intakeMotor.setMode(intakeMode);
        transfer.setMode(transferMode);
    }
}
