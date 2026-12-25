package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

/** FTCLib PID on normalized velocity with feedforward proportional to the requested speed. */
public class Shooter extends FlywheelShooter {
    // Pollen gains
    public static double kPPollen = 4.5;
    public static double kIPollen = 0.21;
    public static double kDPollen = 0;
    public static double kFPollen = 0.9;

    // Nectar gains
    public static double kPNectar = 3;
    public static double kINectar = 0.1;
    public static double kDNectar = 0;
    public static double kFNectar = 0.9;

    private final PIDController controller = new PIDController(0, 0, 0);
    private PIDFCoefficients settlingGains;
    private PIDFCoefficients activeGains;

    public Shooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double farFar, double far, double medium, double near, double standby, double auto) {
        this(hardwareMap, mode, motorName, DEFAULT_MAX_TICKS_PER_SECOND,
                farFar, far, medium, near, standby, auto);
    }

    public Shooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double p, double i, double d, double f,
            double farFar, double far, double medium, double near, double standby, double auto) {
        this(hardwareMap, mode, motorName, farFar, far, medium, near, standby, auto);
        setPIDParameters(p, i, d, f);
    }

    public Shooter(HardwareMap hardwareMap, LinearOpMode mode, String motorName,
            double maxTicksPerSecond, double farFar, double far, double medium,
            double near, double standby, double auto) {
        super(hardwareMap, mode, motorName, DcMotor.RunMode.RUN_WITHOUT_ENCODER,
                maxTicksPerSecond, farFar, far, medium, near, standby, auto);
        if ("nectarFlywheel".equals(motorName)) {
            setPIDParameters(kPNectar, kINectar, kDNectar, kFNectar);
        } else {
            setPIDParameters(kPPollen, kIPollen, kDPollen, kFPollen);
        }
    }

    @Override
    protected void applyGains(PIDFCoefficients coefficients) {
        settlingGains = new PIDFCoefficients(coefficients);
        selectWarmupGains(false);
    }

    @Override
    public PIDFCoefficients getPIDParameters() {
        return new PIDFCoefficients(activeGains);
    }

    @Override
    protected void selectWarmupGains(boolean accelerating) {
        // Avoid integral buildup during spin-up. Keep the motor's normalized P and F.
        activeGains = accelerating
                ? new PIDFCoefficients(settlingGains.p, 0, 0, settlingGains.f)
                : settlingGains;
        controller.reset();
        controller.setPID(activeGains.p, activeGains.i, activeGains.d);
    }

    @Override
    protected void drive(double measuredVelocity, boolean sendCommand) {
        if (getTargetVelocity() <= 0 || !Double.isFinite(measuredVelocity)) {
            stopMotor();
            return;
        }
        double target = getTargetVelocity() / maxTicksPerSecond;
        double pid = controller.calculate(measuredVelocity / maxTicksPerSecond, target);
        flywheel.setPower(Range.clip(pid + activeGains.f * target, 0.0, 1.0));
    }

    @Override
    protected void stopMotor() {
        controller.reset();
        flywheel.setPower(0);
    }

    /** Open-loop power ramp used only by the legacy test OpModes. */
    public void setRawPower(double power) {
        resetControlState();
        controller.reset();
        flywheel.setPower(Double.isFinite(power) ? Range.clip(power, 0.0, 1.0) : 0);
    }
}
