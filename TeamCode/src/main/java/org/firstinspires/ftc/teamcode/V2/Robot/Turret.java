package org.firstinspires.ftc.teamcode.V2.Robot;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS.Pose2D;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

public class Turret {
    public enum Alliance {
        RED("R"), BLUE("B");
        public final String prefix;
        Alliance(String prefix) { this.prefix = prefix; }
    }

    // Hardware Requirements
    private final DcMotorEx turretMotor;
    private final DcMotorEx flywheelMotor;
    private final SparkFunOTOS otos;
    private final AprilTagProcessor aprilTagProcessor;
    private final Alliance alliance;

    // --- Hardcoded Mechanical & Physics Constants ---
    public static double ENCODER_TICKS_PER_REV = 28.0;      // 1:1 Yellow Jacket specs
    public static double DEGREES_PER_COUNT = 0.05;         // Turret gear reduction scaling factor
    public static double GRAVITY_INCHES_PER_SEC2 = 386.09;  // Standard g

    // Physical Layout Profiles from Onshape
    public static double LAUNCH_ANGLE_DEGREES = 82.0;       // Fixed vertical tilt angle
    public static double FLYWHEEL_DIAMETER_INCHES = 4.0;
    public static double EFFICIENCY_FACTOR = 1.25;
    public static double TARGET_HEIGHT_DELTA = 23.5;       // Height from launcher to hive opening

    // Max safe rotational velocity limit for the turret gearbox (in Degrees per Second)
    public static double MAX_TURRET_SPEED_DEG_PER_SEC = 180.0;

    // Internal Variables
    private boolean targetVisible = false;
    private double targetTurretDegrees = 0.0;
    private double targetFlywheelTicksPerSec = 0.0;
    private double targetDistance = 0.0;

    // Positional PID Loop Tuning Coefficients (Outputs target Deg/Sec instead of power!)
    public static double Kp = 6.5;
    public static double Ki = 0.0;
    public static double Kd = 0.15;
    private double lastError = 0.0;
    private double integralSum = 0.0;

    public Turret(HardwareMap hwMap, String turretName, String flywheelName, SparkFunOTOS otos, AprilTagProcessor aprilTagProcessor, Alliance alliance) {
        this.turretMotor = hwMap.get(DcMotorEx.class, turretName);
        this.flywheelMotor = hwMap.get(DcMotorEx.class, flywheelName);
        this.otos = otos;
        this.aprilTagProcessor = aprilTagProcessor;
        this.alliance = alliance;

        // --- CLOSED-LOOP VELOCITY CONFIGURATIONS ---
        this.turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER); // Natively enables Hub Velocity PID
        this.turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        this.flywheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.flywheelMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }

    /**
     * Executes real-time aiming, kinematics updates, and closed-loop hardware commands.
     */
    public void update() {
        int currentTicks = turretMotor.getCurrentPosition();
        double currentDegrees = currentTicks * DEGREES_PER_COUNT;
        targetVisible = false;

        for (AprilTagDetection detection : aprilTagProcessor.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

                if (cluster.metadata != null && cluster.metadata.name.startsWith(alliance.prefix)) {
                    targetDistance = cluster.ftcPose.range;
                    double bearingToTag = cluster.ftcPose.bearing;

                    // 1. HORIZONTAL TRAJECTORY KINEMATICS
                    double horizontalDistX = Math.sqrt(Math.pow(targetDistance, 2) - Math.pow(TARGET_HEIGHT_DELTA, 2));
                    double thetaRad = Math.toRadians(LAUNCH_ANGLE_DEGREES);
                    double numerator = GRAVITY_INCHES_PER_SEC2 * Math.pow(horizontalDistX, 2);
                    double denominator = 2 * Math.pow(Math.cos(thetaRad), 2) * ((horizontalDistX * Math.tan(thetaRad)) - TARGET_HEIGHT_DELTA);

                    double requiredExitVelocity = (denominator > 0) ? Math.sqrt(numerator / denominator) : 196.85;

                    // 2. COMPUTE CLOSED-LOOP FLYWHEEL VELOCITY (Ticks per second)
                    double targetWheelSurfaceSpeed = requiredExitVelocity * EFFICIENCY_FACTOR;
                    double wheelCircumferenceInches = FLYWHEEL_DIAMETER_INCHES * Math.PI;
                    double targetRPS = targetWheelSurfaceSpeed / wheelCircumferenceInches;
                    targetFlywheelTicksPerSec = targetRPS * ENCODER_TICKS_PER_REV;

                    // 3. VEHICLE MOTION COMPENSATION
                    double flightTime = targetDistance / requiredExitVelocity;
                    Pose2D robotVelocity = otos.getVelocity();
                    double turretRelativeRad = Math.toRadians(currentDegrees);
                    double turretCrossVelocity = (-robotVelocity.x * Math.sin(turretRelativeRad)) + (robotVelocity.y * Math.cos(turretRelativeRad));

                    double driftInches = turretCrossVelocity * flightTime;
                    double angleCorrectionDegrees = Math.toDegrees(Math.atan2(driftInches, targetDistance));

                    // Update operational targeting thresholds
                    targetTurretDegrees = currentDegrees + bearingToTag - angleCorrectionDegrees;
                    targetVisible = true;
                    break;
                }
            }
        }

        // 4. COORDINATED HARDWARE SYSTEM EXECUTION
        if (targetVisible) {
            driveTurretVelocityPID(currentDegrees, targetTurretDegrees);
            flywheelMotor.setVelocity(targetFlywheelTicksPerSec);
        } else {
            turretMotor.setVelocity(0.0);
            flywheelMotor.setVelocity(0.0); // Safe standby mode if target is lost
        }
    }

    /**
     * Translates positional angle errors into precise, closed-loop speed commands.
     */
    private void driveTurretVelocityPID(double current, double target) {
        double error = target - current;

        integralSum += error;
        double derivative = error - lastError;
        lastError = error;

        // This output is measured in Degrees per Second!
        double targetDegPerSec = (error * Kp) + (integralSum * Ki) + (derivative * Kd);

        // Enforce maximum structural limits to prevent mechanical gear damage
        targetDegPerSec = Range.clip(targetDegPerSec, -MAX_TURRET_SPEED_DEG_PER_SEC, MAX_TURRET_SPEED_DEG_PER_SEC);

        // Convert Degrees/Sec into clean target Encoder Ticks per Second
        double targetTicksPerSec = targetDegPerSec / DEGREES_PER_COUNT;

        // Command the Control Hub to handle the voltage balancing natively
        turretMotor.setVelocity(targetTicksPerSec);
    }

    public boolean isTargetVisible() { return targetVisible; }
    public double getTargetDistance() { return targetDistance; }
    public double getCurrentTurretDegrees() { return turretMotor.getCurrentPosition() * DEGREES_PER_COUNT; }
}
