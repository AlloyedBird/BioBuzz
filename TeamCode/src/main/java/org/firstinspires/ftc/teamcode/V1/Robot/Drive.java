package org.firstinspires.ftc.teamcode.V1.Robot;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.function.Consumer;
import java.util.function.Function;
import java.util.concurrent.TimeUnit;
import java.util.stream.Collectors;
import java.util.stream.Stream;

public class Drive {
    private final DcMotor leftFront, leftBack, rightBack, rightFront;
    private final SparkFunOTOS otos;
    private final LinearOpMode opMode;
    private SparkFunOTOS.Pose2D pose;
    private double targetX, targetY, targetHeading;
    private boolean moving;
    private long deadlineNanos;
    private long previousTickNanos;
    private final Pid xPid = new Pid(false);
    private final Pid yPid = new Pid(false);
    private final Pid headingPid = new Pid(true);

    private static final double TILE_INCHES = 24.0;
    private static final double LINEAR_TOLERANCE_INCHES = 1.0;
    private static final double ANGULAR_TOLERANCE_DEGREES = 2.0;
    private static final double MAX_POWER = 0.35;
    private static final long TIMEOUT_SECONDS = 10;
    // Starting values only; tune on the robot. Errors are in inches or degrees,
    // and time is in seconds. Translation gains apply independently to field X and Y.
    public static double LINEAR_KP = 0.01, LINEAR_KI = 0.0, LINEAR_KD = 0.001;
    public static double HEADING_KP = 0.02, HEADING_KI = 0.0, HEADING_KD = 0.0;
    // Limit accumulated error to reduce integral windup when motor power saturates.
    public static double LINEAR_INTEGRAL_LIMIT = 10.0; // inch-seconds
    public static double HEADING_INTEGRAL_LIMIT = 30.0; // degree-seconds

    /** Construct during initialization; run movement commands after waitForStart(). */
    public Drive(LinearOpMode opMode) {
        this.opMode = opMode;
        HardwareMap hardwareMap = opMode.hardwareMap;
        leftFront = hardwareMap.get(DcMotorEx.class, "frontLeft");
        leftBack = hardwareMap.get(DcMotorEx.class, "backLeft");
        rightBack = hardwareMap.get(DcMotorEx.class, "backRight");
        rightFront = hardwareMap.get(DcMotorEx.class, "frontRight");
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        forEachMotor(m -> m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER));

        otos = hardwareMap.get(SparkFunOTOS.class, "otos");
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.DEGREES);
        otos.setLinearScalar(1.054666901);
        otos.setAngularScalar(1.0256394205112143);
        otos.setOffset(new SparkFunOTOS.Pose2D(1.0933463029035433, -6.397878091166339, -90));
        // Keep the robot stationary during calibration. Start each instance at the origin.
        otos.calibrateImu();
        otos.resetTracking();
        pose = otos.getPosition();
    }

    /** Moves relative to the robot's current heading and blocks until the move ends. */
    public void driveTiles(float tiles) { moveBlocking(tiles * TILE_INCHES, 0, 0); }

    /** Positive angles turn left. */
    public void setRotateDegrees(double degrees) { moveBlocking(0, 0, degrees); }

    /** Positive tiles strafe right. */
    public void strafeTiles(float tiles) { moveBlocking(0, -tiles * TILE_INCHES, 0); }

    private void moveBlocking(double forward, double left, double degrees) {
        try {
            // LinearOpMode runs on its own thread. If that thread is interrupted while
            // stopping, exit the blocking move and let the finally block stop the motors.
            if (!opMode.opModeIsActive() || Thread.currentThread().isInterrupted()) return;
            startMove(forward, left, degrees);
            while (opMode.opModeIsActive() && !Thread.currentThread().isInterrupted()
                    && tickMovement()) {
                opMode.sleep(20);
            }
        } finally {
            stop();
        }
    }

    private void startMove(double forward, double left, double degrees) {
        stop();
        pose = otos.getPosition();
        double h = Math.toRadians(pose.h);
        targetX = pose.x + forward * Math.cos(h) - left * Math.sin(h);
        targetY = pose.y + forward * Math.sin(h) + left * Math.cos(h);
        targetHeading = pose.h + degrees;
        previousTickNanos = System.nanoTime();
        deadlineNanos = previousTickNanos + TimeUnit.SECONDS.toNanos(TIMEOUT_SECONDS);
        xPid.reset();
        yPid.reset();
        headingPid.reset();
        moving = true;
    }

    /** Refreshes the pose and advances the active move. Returns true while moving. */
    public boolean tickMovement() {
        pose = otos.getPosition();
        if (!moving) return false;
        double dx = targetX - pose.x, dy = targetY - pose.y;
        double headingError = AngleUnit.normalizeDegrees(targetHeading - pose.h);
        long now = System.nanoTime();
        if (Math.hypot(dx, dy) <= LINEAR_TOLERANCE_INCHES
                && Math.abs(headingError) <= ANGULAR_TOLERANCE_DEGREES) {
            stop();
            // Each successful arrival becomes the origin and current facing becomes zero.
            otos.resetTracking();
            pose = otos.getPosition();
            return false;
        }
        if (now >= deadlineNanos) {
            stop();
            return false;
        }
        double dt = (now - previousTickNanos) * 1e-9;
        previousTickNanos = now;
        double fieldX = xPid.calculate(dx, dt, LINEAR_KP, LINEAR_KI, LINEAR_KD, LINEAR_INTEGRAL_LIMIT);
        double fieldY = yPid.calculate(dy, dt, LINEAR_KP, LINEAR_KI, LINEAR_KD, LINEAR_INTEGRAL_LIMIT);
        double h = Math.toRadians(pose.h);
        double forward = fieldX * Math.cos(h) + fieldY * Math.sin(h);
        double left = -fieldX * Math.sin(h) + fieldY * Math.cos(h);
        // This robot's mecanum mixer uses positive strafe right and positive turn clockwise.
        double strafe = -left;
        double turn = -headingPid.calculate(headingError, dt, HEADING_KP, HEADING_KI,
                HEADING_KD, HEADING_INTEGRAL_LIMIT);
        double fl = forward + strafe + turn, fr = forward - strafe - turn;
        double bl = forward - strafe + turn, br = forward + strafe - turn;
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))) / MAX_POWER);
        leftFront.setPower(fl / scale);
        rightFront.setPower(fr / scale);
        leftBack.setPower(bl / scale);
        rightBack.setPower(br / scale);
        return true;
    }

    private static final class Pid {
        private final boolean angular;
        private double integral, previousError;
        private boolean hasPreviousError;

        private Pid(boolean angular) { this.angular = angular; }

        private void reset() {
            integral = 0;
            previousError = 0;
            hasPreviousError = false;
        }

        private double calculate(double error, double dt, double kp, double ki, double kd,
                                 double integralLimit) {
            double derivative = 0;
            if (dt > 0 && hasPreviousError) {
                integral += error * dt;
                double limit = Math.abs(integralLimit);
                integral = Math.max(-limit, Math.min(limit, integral));
                double change = error - previousError;
                if (angular) change = AngleUnit.normalizeDegrees(change);
                derivative = change / dt;
            }
            previousError = error;
            hasPreviousError = true;
            return kp * error + ki * integral + kd * derivative;
        }
    }

    /** Cancel the current move and stop all drive motors. */
    public void stop() {
        moving = false;
        forEachMotor(m -> m.setPower(0));
    }

    /** Pose since the last successful arrival, in inches and degrees. */
    public SparkFunOTOS.Pose2D getPose() { return new SparkFunOTOS.Pose2D(pose.x, pose.y, pose.h); }

    public String gatherMotorPos() {
        return "leftFront Position " + leftFront.getCurrentPosition()
                + "\nleftBack Position " + leftBack.getCurrentPosition()
                + "\nrightBack Position " + rightBack.getCurrentPosition()
                + "\nrightFront Position " + rightFront.getCurrentPosition();
    }
    private void forEachMotor(Consumer<DcMotor> f) {
        Stream.of(leftFront, leftBack, rightBack, rightFront).forEach(f);
    }
    public String forEachMotorString(Function<DcMotor, String> f) {
        return Stream.of(leftFront, leftBack, rightBack, rightFront)
                .map(f).collect(Collectors.joining("\n"));
    }
}
