package org.firstinspires.ftc.teamcode.V1.Robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Blocking autonomous moves for the mecanum drivetrain, positioned by the drive encoders and hub IMU.
 * Inches and degrees. +X is forward, +Y is left, positive heading is counterclockwise.
 */
public class Drive {
    private static final double TILE_INCHES = 24.0;

    // Starting values: tune on the robot.
    public static double LINEAR_KP = 0.04;   // Power per inch of error
    public static double LINEAR_KI = 0.02;   // Power per inch-second of error
    public static double LINEAR_KD = 0.003;  // Power per inch/second, brakes the robot
    public static double HEADING_KP = 0.02;  // Power per degree of error
    public static double HEADING_KI = 0.01;  // Power per degree-second of error
    public static double HEADING_KD = 0.001; // Power per degree/second
    // Only integrate this close to the target, and cap the result, so kI can't build up mid-move.
    public static double LINEAR_I_ZONE_INCHES = 6.0;
    public static double HEADING_I_ZONE_DEGREES = 10.0;
    public static double MAX_I_POWER = 0.10;
    public static double MAX_POWER = 0.5;
    public static double MIN_POWER = 0.10;   // Gets a stopped robot moving again near the target
    public static double LINEAR_TOLERANCE_INCHES = 0.75;
    public static double HEADING_TOLERANCE_DEGREES = 2.0;

    // Below these speeds the robot counts as stopped.
    public static double STOPPED_INCHES_PER_SECOND = 3.0;
    public static double STOPPED_DEGREES_PER_SECOND = 10.0;

    // Give up if the robot turns this far off course, such as when the IMU orientation is wrong.
    private static final double MAX_HEADING_ERROR_DEGREES = 30.0;

    // Each move gets this base time plus its distance at a slow pace, then gives up.
    private static final double TIMEOUT_BASE_SECONDS = 2.0;
    private static final double TIMEOUT_INCHES_PER_SECOND = 12.0;

    // Early in a longer move, every wheel must have counted this far the right way.
    private static final double ENCODER_CHECK_SECONDS = 0.6;
    private static final double ENCODER_CHECK_INCHES = 1.0;
    private static final double ENCODER_CHECK_MIN_MOVE_INCHES = 12.0;
    private static final String[] WHEEL_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};

    private String result = "Not run";

    private final LinearOpMode opMode;
    private final DcMotor frontLeft, frontRight, backLeft, backRight;
    private final MecanumOdometry odometry;

    /** Call before waitForStart(). */
    public Drive(LinearOpMode opMode) {
        this.opMode = opMode;
        frontLeft = setUpMotor("frontLeft", DcMotorSimple.Direction.REVERSE);
        frontRight = setUpMotor("frontRight", DcMotorSimple.Direction.REVERSE);
        backLeft = setUpMotor("backLeft", DcMotorSimple.Direction.REVERSE);
        backRight = setUpMotor("backRight", DcMotorSimple.Direction.FORWARD);

        odometry = new MecanumOdometry(opMode.hardwareMap, frontLeft, frontRight, backLeft, backRight);
    }

    private DcMotor setUpMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = opMode.hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    /** Drives straight while holding heading; negative is backward. Returns false if it gave up. */
    public boolean driveInches(double inches) { return move(inches, 0); }

    /** Positive is forward. Returns false if it gave up. */
    public boolean driveTiles(double tiles) { return move(tiles * TILE_INCHES, 0); }

    /** Strafes while holding heading; positive is right. Returns false if it gave up. */
    public boolean strafeInches(double inches) { return move(0, -inches); }

    /** Positive is right. Returns false if it gave up. */
    public boolean strafeTiles(double tiles) { return move(0, -tiles * TILE_INCHES); }

    /** Moves relative to where the robot is and faces now. Blocks until it arrives or gives up. */
    private boolean move(double forwardInches, double leftInches) {
        MecanumOdometry.Pose pose = getPose();
        double h = Math.toRadians(pose.h);
        double targetX = pose.x + forwardInches * Math.cos(h) - leftInches * Math.sin(h);
        double targetY = pose.y + forwardInches * Math.sin(h) + leftInches * Math.cos(h);
        double targetHeading = pose.h;

        double timeout = TIMEOUT_BASE_SECONDS
                + Math.hypot(forwardInches, leftInches) / TIMEOUT_INCHES_PER_SECOND;
        long start = System.nanoTime();
        long previous = start;
        int[] startTicks = getWheelTicks();
        boolean encodersChecked = Math.hypot(forwardInches, leftInches) < ENCODER_CHECK_MIN_MOVE_INCHES;
        result = "Stopped by the driver station";
        Pid xPid = new Pid(), yPid = new Pid(), headingPid = new Pid();

        try {
            while (opMode.opModeIsActive() && (System.nanoTime() - start) * 1e-9 < timeout) {
                pose = getPose();
                double errorX = targetX - pose.x;
                double errorY = targetY - pose.y;
                double distance = Math.hypot(errorX, errorY);
                double headingError = AngleUnit.normalizeDegrees(targetHeading - pose.h);

                if (Math.abs(headingError) > MAX_HEADING_ERROR_DEGREES) {
                    result = "GAVE UP: turned too far off course";
                    return false;
                }
                if (!encodersChecked && (System.nanoTime() - start) * 1e-9 > ENCODER_CHECK_SECONDS) {
                    encodersChecked = true;
                    String problem = findEncoderProblem(startTicks, forwardInches, leftInches);
                    if (problem != null) {
                        result = "GAVE UP: " + problem;
                        return false;
                    }
                }

                long now = System.nanoTime();
                double dt = (now - previous) * 1e-9;
                previous = now;
                double powerX = xPid.calculate(errorX, dt, LINEAR_KP, LINEAR_KI, LINEAR_KD,
                        LINEAR_I_ZONE_INCHES);
                double powerY = yPid.calculate(errorY, dt, LINEAR_KP, LINEAR_KI, LINEAR_KD,
                        LINEAR_I_ZONE_INCHES);
                double turnLeft = headingPid.calculate(headingError, dt, HEADING_KP, HEADING_KI,
                        HEADING_KD, HEADING_I_ZONE_DEGREES);

                boolean inPosition = distance <= LINEAR_TOLERANCE_INCHES;
                boolean inHeading = Math.abs(headingError) <= HEADING_TOLERANCE_DEGREES;
                boolean stopped = Math.hypot(xPid.rate, yPid.rate) < STOPPED_INCHES_PER_SECOND;
                boolean notTurning = Math.abs(headingPid.rate) < STOPPED_DEGREES_PER_SECOND;
                // Don't finish while coasting through the target.
                if (inPosition && inHeading && stopped && notTurning) {
                    result = "ARRIVED";
                    return true;
                }

                double power = Math.hypot(powerX, powerY);
                if (!inPosition && stopped && power < MIN_POWER) {
                    powerX = MIN_POWER * errorX / distance;
                    powerY = MIN_POWER * errorY / distance;
                } else if (power > MAX_POWER) {
                    powerX *= MAX_POWER / power;
                    powerY *= MAX_POWER / power;
                }
                if (!inHeading && notTurning && Math.abs(turnLeft) < MIN_POWER) {
                    turnLeft = Math.copySign(MIN_POWER, headingError);
                }
                turnLeft = Math.max(-MAX_POWER, Math.min(MAX_POWER, turnLeft));

                // Turn the field directions into robot directions.
                h = Math.toRadians(pose.h);
                double forward = powerX * Math.cos(h) + powerY * Math.sin(h);
                double left = -powerX * Math.sin(h) + powerY * Math.cos(h);
                setPowers(forward, left, turnLeft);

                opMode.telemetry.addData("Distance left (in)", "%.1f", distance);
                opMode.telemetry.addData("Heading error (deg)", "%.1f", headingError);
                opMode.telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x, pose.y, pose.h);
                opMode.telemetry.update();
                opMode.sleep(10);
            }
            if (opMode.opModeIsActive()) result = "GAVE UP: timed out";
            return false;
        } finally {
            stop();
        }
    }

    /** Names each wheel that isn't counting in the direction this move should turn it, or null. */
    private String findEncoderProblem(int[] startTicks, double forward, double left) {
        double[] expected = {forward - left, forward + left, forward + left, forward - left};
        int[] ticks = getWheelTicks();
        StringBuilder bad = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            int change = ticks[i] - startTicks[i];
            double inches = change / MecanumOdometry.TICKS_PER_INCH * Math.signum(expected[i]);
            if (inches < ENCODER_CHECK_INCHES) {
                bad.append(' ').append(WHEEL_NAMES[i]).append('=').append(change);
            }
        }
        return bad.length() == 0 ? null : "bad encoder ticks:" + bad;
    }

    /** Why the last move ended. */
    public String getResult() { return result; }

    private static final class Pid {
        private double integralPower, previousError;
        private double rate;  // Smoothed change in error per second
        private boolean hasPrevious;

        double calculate(double error, double dt, double kp, double ki, double kd, double iZone) {
            if (hasPrevious && dt > 0) {
                rate = 0.7 * rate + 0.3 * (error - previousError) / dt;
                boolean crossedTarget = error * previousError < 0;
                if (crossedTarget || Math.abs(error) > iZone) {
                    integralPower = 0;
                } else {
                    integralPower += ki * error * dt;
                    integralPower = Math.max(-MAX_I_POWER, Math.min(MAX_I_POWER, integralPower));
                }
            }
            previousError = error;
            hasPrevious = true;
            return kp * error + integralPower + kd * rate;
        }
    }

    private void setPowers(double forward, double left, double turnLeft) {
        double fl = forward - left - turnLeft, fr = forward + left + turnLeft;
        double bl = forward + left - turnLeft, br = forward - left + turnLeft;
        // Scale all four together so the direction is kept when one would exceed full power.
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / scale);
        frontRight.setPower(fr / scale);
        backLeft.setPower(bl / scale);
        backRight.setPower(br / scale);
    }

    /** Reads the sensors and returns the current pose in inches and degrees. */
    public MecanumOdometry.Pose getPose() { return odometry.update(); }

    /** Encoder ticks: front left, front right, back left, back right. */
    public int[] getWheelTicks() { return odometry.readTicks(); }

    public void stop() {
        setPowers(0, 0, 0);
    }
}
