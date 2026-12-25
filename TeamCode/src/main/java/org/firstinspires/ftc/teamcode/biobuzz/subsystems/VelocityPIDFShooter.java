package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/** Uses the REV Hub velocity loop. Coefficients are in Hub PIDF units. */
public class VelocityPIDFShooter extends FlywheelShooter {
    // Normalized flywheel speeds as fractions of maxTicksPerSecond.
    public static final double POLLEN_TARGET_SPEED_FAR_FAR = 0.55;
    public static final double POLLEN_TARGET_SPEED_FAR = 0.535;
    public static final double POLLEN_TARGET_SPEED_MEDIUM = 0.52;
    public static final double POLLEN_TARGET_SPEED_NEAR = 0.51;
    public static final double POLLEN_TARGET_SPEED_STANDBY = POLLEN_TARGET_SPEED_NEAR;

    public static final double NECTAR_TARGET_SPEED_FAR_FAR = 0.56;
    public static final double NECTAR_TARGET_SPEED_FAR = 0.54;
    public static final double NECTAR_TARGET_SPEED_MEDIUM = 0.53;
    public static final double NECTAR_TARGET_SPEED_NEAR = 0.52;
    public static final double NECTAR_TARGET_SPEED_STANDBY = 0.1;

    public static final double TARGET_SPEED_AUTO = POLLEN_TARGET_SPEED_MEDIUM;

    private static final PIDFCoefficients ACCELERATION_PIDF = new PIDFCoefficients(10, 0, 0, 25);
    private static final PIDFCoefficients SETTLING_PIDF = new PIDFCoefficients(10, 4, 10, 17);

    public VelocityPIDFShooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double farFar, double far, double medium, double near, double standby, double auto) {
        this(hardwareMap, mode, motorName, DEFAULT_MAX_TICKS_PER_SECOND,
                farFar, far, medium, near, standby, auto);
    }

    public VelocityPIDFShooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double p, double i, double d, double f,
            double farFar, double far, double medium, double near, double standby, double auto) {
        this(hardwareMap, mode, motorName, farFar, far, medium, near, standby, auto);
        setPIDParameters(p, i, d, f);
    }

    public VelocityPIDFShooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double maxTicksPerSecond, double farFar, double far, double medium,
            double near, double standby, double auto) {
        super(hardwareMap, mode, motorName, DcMotor.RunMode.RUN_USING_ENCODER,
                maxTicksPerSecond, farFar, far, medium, near, standby, auto);
    }

    @Override
    protected void applyGains(PIDFCoefficients coefficients) {
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
    }

    @Override
    public PIDFCoefficients getPIDParameters() {
        return flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    protected void selectWarmupGains(boolean accelerating) {
        applyGains(accelerating ? ACCELERATION_PIDF : SETTLING_PIDF);
    }

    /** Direct PID control skips the two-stage handoff that normally selects these gains. */
    public void useSettlingGains() {
        setPIDParameters(SETTLING_PIDF);
    }

    @Override
    protected void drive(double measuredVelocity, boolean sendCommand) {
        if (sendCommand) {
            flywheel.setVelocity(getTargetVelocity());
        }
    }

    @Override
    protected void stopMotor() {
        flywheel.setVelocity(0);
    }
}
