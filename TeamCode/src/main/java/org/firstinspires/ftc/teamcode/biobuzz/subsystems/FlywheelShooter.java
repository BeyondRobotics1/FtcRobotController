package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Shared flywheel controls. Each controller uses its own PIDF units. */
public abstract class FlywheelShooter {
    public static final double DEFAULT_MAX_TICKS_PER_SECOND = 2800.0;
    public static final double DEFAULT_READY_TOLERANCE_TICKS_PER_SECOND = 40.0;
    public static final double DEFAULT_READY_MAX_SPREAD_TICKS_PER_SECOND = 30.0;
    public static final double DEFAULT_READY_STABLE_TIME_SECONDS = 0.15;

    protected final DcMotorEx flywheel;
    private final LinearOpMode mode;
    private final String motorName;
    private final TwoStageWarmup warmup = new TwoStageWarmup();
    protected final double maxTicksPerSecond;

    private final double targetSpeedFarFar;
    private final double targetSpeedFar;
    private final double targetSpeedMedium;
    private final double targetSpeedNear;
    private final double targetSpeedStandBy;
    private final double targetSpeedAuto;

    private ShootingZone shootingLocation = ShootingZone.MEDIUM;
    private double targetVelocity;
    private FlywheelReadiness readiness = new FlywheelReadiness(
            DEFAULT_READY_TOLERANCE_TICKS_PER_SECOND, DEFAULT_READY_STABLE_TIME_SECONDS,
            DEFAULT_READY_MAX_SPREAD_TICKS_PER_SECOND);

    protected FlywheelShooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
                              DcMotor.RunMode runMode, double maxTicksPerSecond,
                              double farFar, double far, double medium, double near,
                              double standby, double auto) {
        if (!Double.isFinite(maxTicksPerSecond) || maxTicksPerSecond <= 0) {
            throw new IllegalArgumentException("maxTicksPerSecond must be positive and finite");
        }
        this.mode = mode;
        this.motorName = motorName;
        this.maxTicksPerSecond = maxTicksPerSecond;
        targetSpeedFarFar = clipTargetSpeed(farFar);
        targetSpeedFar = clipTargetSpeed(far);
        targetSpeedMedium = clipTargetSpeed(medium);
        targetSpeedNear = clipTargetSpeed(near);
        targetSpeedStandBy = clipTargetSpeed(standby);
        targetSpeedAuto = clipTargetSpeed(auto);

        flywheel = hardwareMap.get(DcMotorEx.class, motorName);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setMode(runMode);
    }

    public void setMotorDirection(DcMotorSimple.Direction direction) {
        flywheel.setDirection(direction);
        readiness.reset();
    }

    public void setPIDParameters(double p, double i, double d, double f) {
        setPIDParameters(new PIDFCoefficients(p, i, d, f));
    }

    public void setPIDParameters(PIDFCoefficients coefficients) {
        warmup.reset();
        applyGains(coefficients);
        readiness.reset();
    }

    public abstract PIDFCoefficients getPIDParameters();

    protected abstract void applyGains(PIDFCoefficients coefficients);
    protected abstract void selectWarmupGains(boolean accelerating);

    /** Software PID needs every sample. A Hub can hold the last velocity request. */
    protected abstract void drive(double measuredVelocity, boolean sendCommand);
    protected abstract void stopMotor();

    /** Call once per fresh encoder sample, even if the selected zone has not changed. */
    public void doFlyWheelPID() {
        doFlyWheelPID(0);
    }

    void doFlyWheelPID(double feedOffset) {
        cancelWarmup();
        double velocity = getCurrentVelocity();
        updateTarget(Math.min(maxTicksPerSecond, getSelectedTargetVelocity() + feedOffset));
        drive(velocity, true);
        updateReadinessAndTelemetry(velocity);
    }

    /** Run once per fresh bulk sample. Each flywheel has its own timer and handoff. */
    public void doTwoStageFlyWheelPID(double transitionPercent) {
        doTwoStageFlyWheelPID(transitionPercent, 0);
    }

    void doTwoStageFlyWheelPID(double transitionPercent, double feedOffset) {
        double target = getSelectedTargetVelocity();
        if (target <= 0) {
            stop();
            return;
        }
        double velocity = getCurrentVelocity();
        long now = System.nanoTime();
        TwoStageWarmup.Action action = warmup.update(now, target, velocity, transitionPercent);
        boolean stageChanged = action != TwoStageWarmup.Action.HOLD;
        if (stageChanged) {
            selectWarmupGains(action == TwoStageWarmup.Action.ACCELERATE);
            readiness.reset();
        }
        // A recovery pulse changes only the settling command, never the warm-up target.
        if (!warmup.accelerating()) target = Math.min(maxTicksPerSecond, target + feedOffset);
        boolean targetChanged = target != targetVelocity;
        updateTarget(target);
        drive(velocity, stageChanged || targetChanged);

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

    /** Requests a fraction of maximum velocity. Software PID needs a command every loop. */
    public void setPower(double normalizedSpeed) {
        setTargetSpeed(normalizedSpeed);
    }

    public void setTargetSpeed(double normalizedSpeed) {
        setTargetVelocity(clipTargetSpeed(normalizedSpeed) * maxTicksPerSecond);
    }

    /** For software PID, repeat this command every control loop to hold a custom speed. */
    public void setTargetVelocity(double ticksPerSecond) {
        if (!Double.isFinite(ticksPerSecond) || ticksPerSecond <= 0) {
            stop();
            return;
        }
        cancelWarmup();
        updateTarget(Math.min(ticksPerSecond, maxTicksPerSecond));
        drive(getCurrentVelocity(), true);
    }

    private void updateTarget(double velocity) {
        if (Math.abs(velocity - targetVelocity) > 1e-6) {
            readiness.reset();
        }
        targetVelocity = velocity;
    }

    public void stop() {
        stopMotor();
        resetControlState();
    }

    protected final void resetControlState() {
        targetVelocity = 0;
        cancelWarmup();
        readiness.reset();
    }

    private void cancelWarmup() {
        if (warmup.reset() == TwoStageWarmup.Action.SETTLE) {
            selectWarmupGains(false);
            readiness.reset();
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
        return Double.isFinite(normalizedSpeed) ? Range.clip(normalizedSpeed, 0.0, 1.0) : 0.0;
    }
}
