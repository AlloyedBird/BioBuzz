package org.firstinspires.ftc.teamcode.V1.Robot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Robot position from the four drive motor encoders, with heading from the Control Hub's IMU.
 * Inches and degrees. +X is forward, +Y is left, positive heading is counterclockwise.
 *
 * Set the motor directions first: they also set which way each encoder counts.
 */
public class MecanumOdometry {
    // --- MEASURE THESE ON THE ROBOT ---
    // 312 RPM Yellow Jackets (537.7 ticks per rev) on 110 mm wheels.
    // After a taped run: new value = old value * inches on screen / real inches.
    public static double TICKS_PER_INCH = 537.7 / (Math.PI * 110.0 / 25.4);
    // Mecanum wheels slip sideways. Real strafe distance / distance on screen.
    public static double STRAFE_CORRECTION = 1.0;
    // The front right encoder counts opposite to its motor, most likely because that motor's red and
    // black power wires are swapped. Set this to false if the wiring is fixed.
    public static boolean FRONT_RIGHT_ENCODER_REVERSED = true;
    // How the Control Hub is mounted. Turning the robot left must increase the heading.
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    /** Immutable position (inches, degrees) or velocity (inches/second, degrees/second). */
    public static final class Pose {
        public final double x, y, h;
        public Pose(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }
    }

    private final DcMotor frontLeft, frontRight, backLeft, backRight;
    private final IMU imu;
    private int lastFl, lastFr, lastBl, lastBr;
    private double lastYaw;
    private long lastTime;
    private Pose pose = new Pose(0, 0, 0);
    private Pose velocity = new Pose(0, 0, 0);

    /** Starts at (0, 0, 0). Set the motor directions before calling this. */
    public MecanumOdometry(HardwareMap hardwareMap, DcMotor frontLeft, DcMotor frontRight,
                           DcMotor backLeft, DcMotor backRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
        imu = createImu(hardwareMap);
        lastFl = frontLeft.getCurrentPosition();
        lastFr = readFrontRight();
        lastBl = backLeft.getCurrentPosition();
        lastBr = backRight.getCurrentPosition();
        lastYaw = readYaw(imu);
        lastTime = System.nanoTime();
    }

    /** The Control Hub's IMU, set up for how the hub is mounted on this robot. */
    public static IMU createImu(HardwareMap hardwareMap) {
        IMU imu = hardwareMap.get(IMU.class, "imu");
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)))) {
            throw new IllegalStateException("Control Hub IMU did not start");
        }
        return imu;
    }

    /** Degrees, counterclockwise positive. */
    public static double readYaw(IMU imu) {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private int readFrontRight() {
        int ticks = frontRight.getCurrentPosition();
        return FRONT_RIGHT_ENCODER_REVERSED ? -ticks : ticks;
    }

    /** Front left, front right, back left, back right. All count up when driving forward. */
    public int[] readTicks() {
        return new int[]{frontLeft.getCurrentPosition(), readFrontRight(),
                backLeft.getCurrentPosition(), backRight.getCurrentPosition()};
    }

    /** Reads the encoders and IMU. Call once per loop. */
    public Pose update() {
        int fl = frontLeft.getCurrentPosition(), fr = readFrontRight();
        int bl = backLeft.getCurrentPosition(), br = backRight.getCurrentPosition();
        double yaw = readYaw(imu);
        long now = System.nanoTime();

        double dFl = (fl - lastFl) / TICKS_PER_INCH, dFr = (fr - lastFr) / TICKS_PER_INCH;
        double dBl = (bl - lastBl) / TICKS_PER_INCH, dBr = (br - lastBr) / TICKS_PER_INCH;
        double turn = AngleUnit.normalizeDegrees(yaw - lastYaw);
        double dt = (now - lastTime) * 1e-9;
        lastFl = fl;
        lastFr = fr;
        lastBl = bl;
        lastBr = br;
        lastYaw = yaw;
        lastTime = now;

        // Turning cancels out of both of these.
        double forward = (dFl + dFr + dBl + dBr) / 4;
        double left = (-dFl + dFr + dBl - dBr) / 4 * STRAFE_CORRECTION;

        // Use the heading halfway through this step.
        double h = Math.toRadians(pose.h + turn / 2);
        double dx = forward * Math.cos(h) - left * Math.sin(h);
        double dy = forward * Math.sin(h) + left * Math.cos(h);
        pose = new Pose(pose.x + dx, pose.y + dy, AngleUnit.normalizeDegrees(pose.h + turn));
        if (dt > 0) velocity = new Pose(dx / dt, dy / dt, turn / dt);
        return pose;
    }

    /** As of the last update(). */
    public Pose getPose() { return pose; }

    /** Field directions, as of the last update(). */
    public Pose getVelocity() { return velocity; }

    /** Declares where the robot is now. */
    public void setPose(double x, double y, double headingDegrees) {
        update();  // Drop any movement from before this call
        pose = new Pose(x, y, headingDegrees);
    }
}
