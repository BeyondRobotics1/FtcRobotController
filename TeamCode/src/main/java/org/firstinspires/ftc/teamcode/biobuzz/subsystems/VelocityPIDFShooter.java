package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Flywheel controller that uses the REV Hub's RUN_USING_ENCODER velocity PIDF loop.
 *
 * <p>Target speeds are expressed as a fraction of {@code maxTicksPerSecond}. The Hub runs
 * the time-critical control loop; {@link #doFlyWheelPID()} selects the requested speed and
 * updates the ready-to-fire state.</p>
 *
 * <p>Use REV Hub velocity PIDF coefficients for this controller.</p>
 */
public class VelocityPIDFShooter {
    public static final double DEFAULT_MAX_TICKS_PER_SECOND = 2800.0;

    // Normalized flywheel speeds as fractions of maxTicksPerSecond.
    public static final double POLLEN_TARGET_SPEED_FAR_FAR = 0.55;
    public static final double POLLEN_TARGET_SPEED_FAR = 0.535;
    public static final double POLLEN_TARGET_SPEED_MEDIUM = 0.52;
    public static final double POLLEN_TARGET_SPEED_NEAR = 0.5;
    public static final double POLLEN_TARGET_SPEED_STANDBY = POLLEN_TARGET_SPEED_NEAR;

    public static final double NECTAR_TARGET_SPEED_FAR_FAR = 0.56;
    public static final double NECTAR_TARGET_SPEED_FAR = 0.54;
    public static final double NECTAR_TARGET_SPEED_MEDIUM = 0.53;
    public static final double NECTAR_TARGET_SPEED_NEAR = 0.52;
    public static final double NECTAR_TARGET_SPEED_STANDBY = 0.45;

    public static final double TARGET_SPEED_AUTO_AT_FLOWER = 0.52;

    public static final double DEFAULT_READY_TOLERANCE_TICKS_PER_SECOND = 40.0;
    public static final double DEFAULT_READY_MAX_SPREAD_TICKS_PER_SECOND = 30.0;
    public static final double DEFAULT_READY_STABLE_TIME_SECONDS = 0.15;
    private static final PIDFCoefficients ACCELERATION_PIDF = new PIDFCoefficients(10, 0, 0, 25);
    private static final PIDFCoefficients SETTLING_PIDF = new PIDFCoefficients(10, 4, 10, 17);

    private final DcMotorEx flywheel;
    private final LinearOpMode mode;
    private final String motorName;
    private final TwoStageWarmup warmup = new TwoStageWarmup();
    private final double maxTicksPerSecond;

    private final double targetSpeedFarFar;
    private final double targetSpeedFar;
    private final double targetSpeedMedium;
    private final double targetSpeedNear;
    private final double targetSpeedStandBy;
    private final double targetSpeedAuto;

    private ShootingZone shootingLocation = ShootingZone.MEDIUM;
    private double targetSpeed;
    private double targetVelocity;
    private FlywheelReadiness readiness = new FlywheelReadiness(
            DEFAULT_READY_TOLERANCE_TICKS_PER_SECOND, DEFAULT_READY_STABLE_TIME_SECONDS,
            DEFAULT_READY_MAX_SPREAD_TICKS_PER_SECOND);

    /**
     * Uses the velocity PIDF coefficients supplied by the configured motor type.
     */
    public VelocityPIDFShooter(HardwareMap hardwareMap,
                               LinearOpMode mode,
                               String motorName,
                               double initTargetSpeedFarFar,
                               double initTargetSpeedFar,
                               double initTargetSpeedMedium,
                               double initTargetSpeedNear,
                               double initTargetSpeedStandBy,
                               double initTargetSpeedAuto) {
        this(hardwareMap,
                mode,
                motorName,
                DEFAULT_MAX_TICKS_PER_SECOND,
                initTargetSpeedFarFar,
                initTargetSpeedFar,
                initTargetSpeedMedium,
                initTargetSpeedNear,
                initTargetSpeedStandBy,
                initTargetSpeedAuto);
    }

    /**
     * Uses the velocity PIDF coefficients supplied by the configured motor type.
     */
    public VelocityPIDFShooter(HardwareMap hardwareMap,
                               LinearOpMode mode,
                               String motorName,
                               double maxTicksPerSecond,
                               double initTargetSpeedFarFar,
                               double initTargetSpeedFar,
                               double initTargetSpeedMedium,
                               double initTargetSpeedNear,
                               double initTargetSpeedStandBy,
                               double initTargetSpeedStandAuto) {
        if (maxTicksPerSecond <= 0) {
            throw new IllegalArgumentException("maxTicksPerSecond must be greater than zero");
        }

        this.mode = mode;
        this.motorName = motorName;
        this.maxTicksPerSecond = maxTicksPerSecond;
        targetSpeedFarFar = clipTargetSpeed(initTargetSpeedFarFar);
        targetSpeedFar = clipTargetSpeed(initTargetSpeedFar);
        targetSpeedMedium = clipTargetSpeed(initTargetSpeedMedium);
        targetSpeedNear = clipTargetSpeed(initTargetSpeedNear);
        targetSpeedStandBy = clipTargetSpeed(initTargetSpeedStandBy);
        targetSpeed = targetSpeedStandBy;
        targetSpeedAuto = clipTargetSpeed(initTargetSpeedStandAuto);

        flywheel = hardwareMap.get(DcMotorEx.class, motorName);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Convenience constructor that applies explicit REV Hub velocity PIDF coefficients.
     */
    public VelocityPIDFShooter(HardwareMap hardwareMap,
                               LinearOpMode mode,
                               String motorName,
                               double initKP,
                               double initKI,
                               double initKD,
                               double initKF,
                               double initTargetSpeedFarFar,
                               double initTargetSpeedFar,
                               double initTargetSpeedMedium,
                               double initTargetSpeedNear,
                               double initTargetSpeedStandBy,
                               double initTargetSpeedAuto) {
        this(hardwareMap,
                mode,
                motorName,
                initTargetSpeedFarFar,
                initTargetSpeedFar,
                initTargetSpeedMedium,
                initTargetSpeedNear,
                initTargetSpeedStandBy,
                initTargetSpeedAuto);
        setPIDParameters(initKP, initKI, initKD, initKF);
    }

    /** Applies PIDF coefficients to the Hub's RUN_USING_ENCODER velocity controller. */
    public void setPIDParameters(double newKP, double newKI, double newKD, double newKF) {
        setPIDParameters(new PIDFCoefficients(newKP, newKI, newKD, newKF));
    }

    /** Applies a complete coefficient set, including its motor-control algorithm. */
    public void setPIDParameters(PIDFCoefficients coefficients) {
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
        readiness.reset();
    }

    public PIDFCoefficients getPIDParameters() {
        return flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Selects the location target, commands it with setVelocity(), and updates readiness.
     * Call once per active OpMode loop.
     */
    public void doFlyWheelPID() {
        setTargetSpeed(getSelectedTargetSpeed());
        updateReadinessAndTelemetry(getCurrentVelocity());
    }

    /** Run once per fresh bulk sample. Each flywheel has its own timer and handoff. */
    public void doTwoStageFlyWheelPID(double transitionPercent) {
        double target = getSelectedTargetVelocity();
        if (target <= 0) {
            stop();
            return;
        }
        double velocity = getCurrentVelocity();
        long now = System.nanoTime();
        TwoStageWarmup.Action action = warmup.update(now, target, velocity, transitionPercent);
        if (action == TwoStageWarmup.Action.ACCELERATE) {
            setPIDParameters(ACCELERATION_PIDF);
        } else if (action == TwoStageWarmup.Action.SETTLE) {
            setPIDParameters(SETTLING_PIDF);
        }
        if (action != TwoStageWarmup.Action.HOLD || target != targetVelocity) {
            setTargetSpeed(getSelectedTargetSpeed());
        }

        WarmupSequence sequence = warmup.sequence();
        if (warmup.accelerating()) {
            if (mode != null) {
                mode.telemetry.addData(motorName + " acceleration", "%.0f ms, %.0f / %.1f ticks/s",
                        warmup.elapsedMs(now), velocity, sequence.handoffVelocity);
            }
            return;
        }
        if (mode != null && sequence != null) {
            mode.telemetry.addData(motorName + " PIDF handoff", "%s at %.0f ms, %.0f ticks/s",
                    sequence.timedOut() ? "Timeout" : "Velocity",
                    sequence.getHandoffMs(), sequence.getMeasuredAtHandoff());
        }
        updateReadinessAndTelemetry(velocity);
    }

    private void updateReadinessAndTelemetry(double velocity) {
        readiness.update(System.nanoTime(), targetVelocity, velocity);

        if (mode != null) {
            mode.telemetry.addData(motorName + " target (ticks/s)", targetVelocity);
            mode.telemetry.addData(motorName + " velocity (ticks/s)", velocity);
            mode.telemetry.addData(motorName + " error (ticks/s)", targetVelocity - velocity);
            mode.telemetry.addData(motorName + " ready", readiness.isReady());
        }
    }

    /**
     * Commands a normalized velocity. This method replaces the old class's open-loop power
     * behavior so existing warm-up call sites can remain velocity controlled.
     */
    public void setPower(double normalizedSpeed) {
        cancelWarmup();
        setTargetSpeed(normalizedSpeed);
    }

    public void setTargetSpeed(double normalizedSpeed) {
        double newTargetSpeed = clipTargetSpeed(normalizedSpeed);
        double newTargetVelocity = newTargetSpeed * maxTicksPerSecond;

        if (Math.abs(newTargetVelocity - targetVelocity) > 1e-6) {
            readiness.reset();
        }

        targetSpeed = newTargetSpeed;
        targetVelocity = newTargetVelocity;
        flywheel.setVelocity(targetVelocity);
    }

    public void setTargetVelocity(double ticksPerSecond) {
        double clippedVelocity = Range.clip(ticksPerSecond, 0.0, maxTicksPerSecond);
        setTargetSpeed(clippedVelocity / maxTicksPerSecond);
    }

    public void stop() {
        targetSpeed = 0;
        targetVelocity = 0;
        flywheel.setVelocity(0);
        cancelWarmup();
        readiness.reset();
    }

    private void cancelWarmup() {
        if (warmup.reset() == TwoStageWarmup.Action.SETTLE) {
            setPIDParameters(SETTLING_PIDF);
        }
    }

    public boolean getIsFlyWheelReady() {
        return readiness.isReady();
    }

    public double getReadyVelocitySpread() {
        return readiness.getSpread();
    }

    public double getCurrentVelocity() {
        return Math.abs(flywheel.getVelocity());
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** Selected preset in ticks/s, available before the first motor command. */
    public double getSelectedTargetVelocity() {
        return getSelectedTargetSpeed() * maxTicksPerSecond;
    }

    public double getVelocityError() {
        return targetVelocity - getCurrentVelocity();
    }

    public double getCurrentAmps() {
        return flywheel.getCurrent(CurrentUnit.AMPS);
    }

    public double getAppliedPower() {
        return Math.abs(flywheel.getPower());
    }

    public void setShootingLocation(ShootingZone position) {
        if (position == null) {
            throw new IllegalArgumentException("position cannot be null");
        }

        if (shootingLocation != position) {
            shootingLocation = position;
            readiness.reset();
        }
    }

    public ShootingZone getShooterPosition() {
        return shootingLocation;
    }

    /**
     * Sets how close and for how long the measured velocity must remain near the target.
     */
    public void setReadyCriteria(double toleranceTicksPerSecond, double stableTimeSeconds) {
        setReadyCriteria(toleranceTicksPerSecond, stableTimeSeconds,
                DEFAULT_READY_MAX_SPREAD_TICKS_PER_SECOND);
    }

    /** Also limits the difference between the highest and lowest speeds in the window. */
    public void setReadyCriteria(double toleranceTicksPerSecond, double stableTimeSeconds,
                                 double maxSpreadTicksPerSecond) {
        readiness = new FlywheelReadiness(toleranceTicksPerSecond, stableTimeSeconds,
                maxSpreadTicksPerSecond);
    }

    private double getSelectedTargetSpeed() {
        switch (shootingLocation) {
            case NEAR:
                return targetSpeedNear;
            case FAR:
                return targetSpeedFar;
            case FAR_FAR:
                return targetSpeedFarFar;
            case NOT_IN_SHOOTING_RANGE:
                return targetSpeedStandBy;
            case AUTO:
                return targetSpeedAuto;
            case MEDIUM:
            default:
                return targetSpeedMedium;
        }
    }

    private static double clipTargetSpeed(double normalizedSpeed) {
        return Range.clip(normalizedSpeed, 0.0, 1.0);
    }
}
