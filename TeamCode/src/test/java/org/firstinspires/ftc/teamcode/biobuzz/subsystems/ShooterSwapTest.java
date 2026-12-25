package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import java.lang.reflect.Proxy;

/** Run the same OpMode calls against both controllers using simulated encoder samples. */
public final class ShooterSwapTest {
    public static void main(String[] args) {
        Motors hardware = new Motors();
        exercise(new VelocityPIDFShooterGroup(hardware, null), hardware, false);
        hardware = new Motors();
        exercise(new ShooterGroup(hardware, null), hardware, true);
        matchFeed();
        System.out.println("Shooter swap checks passed");
    }

    private static void matchFeed() {
        Motors hardware = new Motors();
        VelocityPIDFShooterGroup group = new VelocityPIDFShooterGroup(hardware, null);
        Intake intake = new Intake(hardware, null);
        double[] volts = {11.25};
        PollenFeed feed = new PollenFeed(intake, group.getPollenShooter(), () -> volts[0]);
        check(PollenFeed.ENABLE_VOLTAGE_COMPENSATION && PollenFeed.ENABLE_REV_COMPENSATION,
                "both compensation switches default on");
        group.setShootingLocation(ShootingZone.AUTO);
        hardware.pollen.velocity = 1456;
        group.doTwoStageFlyWheelPID(95);
        near(hardware.pollen.request, 1456);
        hardware.pollen.velocity = 1300;
        double nectar = hardware.nectar.request;
        for (int flags = 0; flags < 4; flags++) {
            PollenFeed.ENABLE_VOLTAGE_COMPENSATION = (flags & 1) != 0;
            PollenFeed.ENABLE_REV_COMPENSATION = (flags & 2) != 0;
            near(feed.update(0, 15), 0);
            near(hardware.intake.power, -0.65);
            near(hardware.transfer.power, (flags & 1) != 0 ? 0.80 : 0.75);
            near(feed.update(99_000_000L, 15), 0);
            group.doTwoStageFlyWheelPID(95, feed.update(100_000_000L, 11));
            near(hardware.pollen.request, (flags & 2) != 0 ? 1556 : 1456);
            near(hardware.nectar.request, nectar);
            near(hardware.pollen.gains.i, 4);
            group.doTwoStageFlyWheelPID(95, feed.update(599_000_000L, 8));
            near(hardware.pollen.request, (flags & 2) != 0 ? 1556 : 1456);
            group.doTwoStageFlyWheelPID(95, feed.update(600_000_000L, 8));
            near(hardware.pollen.request, 1456);
            near(hardware.pollen.gains.i, 4);
            feed.end();
        }

        group.setPollenShootingLocation(ShootingZone.MEDIUM);
        group.getPollenShooter().useSettlingGains();
        // TeleOp must feed every nonempty load. Only a full starting mask arms REV.
        for (int mask = 1; mask <= 15; mask++) {
            intake.setIntakeMode(Intake.IntakeMode.IDLE);
            group.doFlyWheelPID(feed.update(0, mask));
            check(feed.isFeeding(), "feed started for mask " + mask);
            near(hardware.intake.power, -0.65);
            near(hardware.transfer.power, 0.80);
            near(hardware.pollen.request, 1456);
            group.doFlyWheelPID(feed.update(100_000_000L, mask));
            near(hardware.pollen.request, mask == 15 ? 1556 : 1456);
            near(hardware.intake.power, -0.65);
            near(hardware.transfer.power, 0.80);
            feed.end();
            group.doFlyWheelPID(0);
            check(!feed.isFeeding(), "release ends feed for mask " + mask);
            near(hardware.pollen.request, 1456);
        }
        near(feed.update(0, 7), 0);
        near(feed.update(100_000_000L, 15), 0); // Started partially loaded.
        feed.end();
        near(feed.update(0, 15), 0);
        volts[0] = 10;
        feed.update(39_000_000L, 15);
        near(hardware.transfer.power, 0.80);
        feed.update(40_000_000L, 15);
        near(hardware.transfer.power, 0.85);
        volts[0] = Double.NaN;
        group.doFlyWheelPID(feed.update(100_000_000L, 15));
        near(hardware.transfer.power, 0.75);
        near(hardware.pollen.request, 1556);
        PollenFeed.ENABLE_REV_COMPENSATION = false;
        group.doFlyWheelPID(feed.update(110_000_000L, 11));
        near(hardware.pollen.request, 1456);
        PollenFeed.ENABLE_REV_COMPENSATION = true;
        near(feed.update(130_000_000L, 11), 0);
        feed.end();
        near(feed.update(200_000_000L, 15), 0);
        near(feed.update(300_000_000L, 9), 100);
        near(feed.update(310_000_000L, 0), 0);
        near(feed.update(330_000_000L, 15), 0);
        feed.end();
        group.stop();
    }

    private static void exercise(FlywheelShooterGroup<?> group, Motors hardware, boolean software) {
        FlywheelShooter pollen = group.getPollenShooter();
        FlywheelShooter nectar = group.getNectarShooter();
        DcMotor.RunMode expected = software ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER;
        check(hardware.pollen.mode == expected && hardware.nectar.mode == expected, "motor modes");

        group.setShootingLocation(ShootingZone.AUTO);
        near(pollen.getSelectedTargetVelocity(), VelocityPIDFShooter.TARGET_SPEED_AUTO * 2800);
        near(nectar.getSelectedTargetVelocity(), VelocityPIDFShooter.NECTAR_TARGET_SPEED_STANDBY * 2800);
        group.setShootingLocation(ShootingZone.MEDIUM);
        group.doTwoStageFlyWheelPID(85);
        double target = pollen.getSelectedTargetVelocity();
        near(pollen.getTargetVelocity(), target);
        near(pollen.getPIDParameters().i, 0);
        check(!group.isPollenFlyWheelReady(), "no readiness during acceleration");
        int writes = hardware.pollen.writes;
        hardware.pollen.velocity = 0.8 * target;
        group.doTwoStageFlyWheelPID(85);
        check(hardware.pollen.writes == writes + (software ? 1 : 0), "control on hold");
        if (software) {
            check(hardware.pollen.power > 0 && hardware.pollen.power < 1, "feedback on hold");
        } else {
            near(hardware.pollen.request, target);
        }

        hardware.pollen.velocity = target;
        pollen.setReadyCriteria(40, 0, 30);
        group.doTwoStageFlyWheelPID(85);
        near(pollen.getPIDParameters().i, software ? Shooter.kIPollen : 4);
        near(nectar.getPIDParameters().i, 0);
        check(group.isPollenFlyWheelReady() && !group.isNectarFlyWheelReady(), "independent handoff");
        group.setPollenShootingLocation(ShootingZone.FAR);
        check(!group.isPollenFlyWheelReady(), "clear readiness on zone change");

        group.enableNectarShooter(false);
        near(hardware.nectar.power, 0);
        near(hardware.nectar.request, 0);
        near(nectar.getTargetVelocity(), 0);
        near(nectar.getPIDParameters().i, software ? Shooter.kINectar : 4);
        group.setPower(0.5);
        near(pollen.getTargetVelocity(), 1400);
        near(nectar.getTargetVelocity(), 0);
        group.togglePollenShooter();
        near(group.getTotalCurrentAmps(), 0);
        group.toggleNectarShooter();
        group.doFlyWheelPID();
        near(group.getTotalCurrentAmps(), 2);
        near(nectar.getTargetVelocity(), nectar.getSelectedTargetVelocity());
        nectar.setPIDParameters(1, 0.2, 0, 0.8);
        near(nectar.getPIDParameters().f, 0.8);
        nectar.setTargetVelocity(4100);
        near(nectar.getTargetVelocity(), 2800);
        group.stop();
        near(hardware.nectar.power, 0);
        near(hardware.nectar.request, 0);
        check(!group.isNectarFlyWheelReady(), "stop clears readiness");
    }

    private static void near(double actual, double expected) {
        check(Math.abs(actual - expected) < 1e-6, "expected " + expected + ", got " + actual);
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static final class Motors extends HardwareMap {
        final Motor pollen = new Motor();
        final Motor nectar = new Motor();
        final Motor intake = new Motor();
        final Motor transfer = new Motor();

        Motors() {
            super(null, null);
            intake.mode = transfer.mode = DcMotor.RunMode.RUN_USING_ENCODER;
        }

        @Override
        public <T> T get(Class<? extends T> type, String name) {
            if ("pollenFlywheel".equals(name)) return type.cast(pollen.device);
            if ("nectarFlywheel".equals(name)) return type.cast(nectar.device);
            if ("intake".equals(name)) return type.cast(intake.device);
            if ("transfer".equals(name)) return type.cast(transfer.device);
            throw new AssertionError(name);
        }
    }

    private static final class Motor {
        DcMotor.RunMode mode;
        PIDFCoefficients gains;
        double velocity;
        double request;
        double power;
        int writes;

        final DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setDirection":
                        case "setZeroPowerBehavior": return null;
                        case "setMode": mode = (DcMotor.RunMode) args[0]; return null;
                        case "getVelocity": return velocity;
                        case "getCurrent": return 2.0;
                        case "setPIDFCoefficients":
                            check(mode == DcMotor.RunMode.RUN_USING_ENCODER, "Hub gains on software motor");
                            gains = (PIDFCoefficients) args[1];
                            return null;
                        case "getPIDFCoefficients": return gains;
                        case "setPower":
                            check(mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER, "power on Hub motor");
                            power = (double) args[0];
                            writes++;
                            return null;
                        case "setVelocity":
                            check(mode == DcMotor.RunMode.RUN_USING_ENCODER, "velocity on software motor");
                            request = (double) args[0];
                            writes++;
                            return null;
                        default: throw new AssertionError(method);
                    }
                });
    }
}
