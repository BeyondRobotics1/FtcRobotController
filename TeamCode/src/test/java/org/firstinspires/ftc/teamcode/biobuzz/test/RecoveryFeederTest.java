package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;

import java.lang.reflect.Proxy;

/** Simulated Hub commands, including switching back to loading between bursts. */
public final class RecoveryFeederTest {
    public static void main(String[] args) {
        Motors motors = new Motors(true);
        Intake intake = new Intake(motors, null);
        RecoveryFeeder feeder = new RecoveryFeeder(motors, intake);
        feeder.initialize();
        FeedSettings velocity = new FeedSettings(FeedSettings.Mode.VELOCITY, 65, 75, 1400, true);
        check(feeder.prepare(velocity), "prepare velocity");
        check(motors.transfer.mode == DcMotor.RunMode.RUN_USING_ENCODER
                && motors.transfer.request == 0 && motors.intake.power == 0, "stopped before feed");
        feeder.start(12);
        feeder.updateVoltage(11);
        check(motors.intake.power == -0.65 && motors.transfer.request == 1400
                && motors.transfer.power == 0, "independent power and velocity");
        check(feeder.velocity() == 1380 && feeder.currentAmps() == 2.1, "transfer feedback");
        check(!feeder.feedbackLost(240, 0) && !feeder.feedbackLost(250, 1380)
                && !feeder.feedbackLost(499, 0) && feeder.feedbackLost(500, 0), "motion timeout");
        check(feeder.feedbackLost(501, Double.NaN), "invalid feedback");
        feeder.stop();
        check(motors.intake.power == 0 && motors.transfer.request == 0
                && motors.transfer.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER, "velocity stopped");
        intake.setIntakeMode(Intake.IntakeMode.IN);
        check(motors.transfer.power == 0.9 && motors.intake.power == -0.9, "load after velocity");
        feeder.stop();
        FeedSettings power = new FeedSettings(FeedSettings.Mode.POWER, 65, 75, 1400, true);
        check(feeder.prepare(power), "prepare power");
        feeder.start(11);
        feeder.updateVoltage(13);
        check(motors.intake.power == -0.65 && motors.transfer.power == 0.75
                && feeder.velocity() == 600 && !feeder.feedbackLost(500, 0), "power and intake encoder");
        feeder.stop();
        check(motors.transfer.power == 0 && motors.intake.power == 0, "both motors stopped");
        FeedSettings compensated = new FeedSettings(FeedSettings.Mode.VOLTAGE_COMPENSATED, 65, 75, 0, false);
        check(feeder.prepare(compensated), "prepare voltage compensation");
        feeder.start(11.5);
        check(Math.abs(motors.transfer.power - 9.0 / 11.5) < 1e-9
                && motors.intake.power == -0.65 && feeder.velocity() == 1380, "compensated from startup");
        feeder.updateVoltage(13);
        check(Math.abs(motors.transfer.power - 9.0 / 13) < 1e-9
                && feeder.commandedPower() == motors.transfer.power, "live voltage change");
        feeder.updateVoltage(10);
        check(motors.transfer.power == 0.85 && motors.intake.power == -0.65, "upper limit");
        feeder.updateVoltage(14);
        check(motors.transfer.power == 0.65, "lower limit");
        feeder.updateVoltage(Double.NaN);
        check(motors.transfer.power == 0.75, "loss of voltage reading");
        feeder.stop();
        feeder.updateVoltage(11);
        check(motors.transfer.power == 0 && motors.intake.power == 0 && feeder.commandedPower() == 0,
                "no restart during recovery");
        check(feeder.prepare(velocity), "next spin");
        feeder.stop();
        feeder.restoreModes();
        check(motors.transfer.mode == DcMotor.RunMode.RUN_USING_ENCODER
                && motors.intake.mode == DcMotor.RunMode.RUN_USING_ENCODER, "restore original modes");

        Motors basic = new Motors(false);
        feeder = new RecoveryFeeder(basic, new Intake(basic, null));
        feeder.initialize();
        check(!feeder.prepare(velocity) && feeder.prepare(power), "basic motor allows power only");
        System.out.println("Recovery feeder checks passed");
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static final class Motors extends HardwareMap {
        final Motor intake = new Motor(true, 600);
        final Motor transfer;

        Motors(boolean velocitySupported) {
            super(null, null);
            transfer = new Motor(velocitySupported, 1380);
        }

        @Override
        public <T> T get(Class<? extends T> type, String name) {
            if ("intake".equals(name)) return type.cast(intake.device);
            if ("transfer".equals(name)) return type.cast(transfer.device);
            throw new AssertionError(name);
        }
    }

    private static final class Motor {
        final DcMotor device;
        DcMotor.RunMode mode = DcMotor.RunMode.RUN_USING_ENCODER;
        double request;
        double power;

        Motor(boolean extended, double speed) {
            Class<?> type = extended ? DcMotorEx.class : DcMotor.class;
            device = (DcMotor) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type},
                    (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "setDirection":
                            case "setZeroPowerBehavior": return null;
                            case "getMode": return mode;
                            case "setMode":
                                check(power == 0 && request == 0, "mode change with active motor");
                                mode = (DcMotor.RunMode) args[0];
                                return null;
                            case "setPower":
                                power = (double) args[0];
                                check(power == 0 || mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER, "power mode");
                                return null;
                            case "setVelocity":
                                check(mode == DcMotor.RunMode.RUN_USING_ENCODER, "encoder mode");
                                request = (double) args[0];
                                return null;
                            case "getVelocity": return speed;
                            case "getCurrent": return 2.1;
                            default: throw new AssertionError(method);
                        }
                    });
        }
    }
}
