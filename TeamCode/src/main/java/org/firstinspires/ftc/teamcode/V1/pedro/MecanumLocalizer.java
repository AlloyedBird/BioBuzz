package org.firstinspires.ftc.teamcode.V1.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.V1.Robot.MecanumOdometry;

/** Lets Pedro use the drive motor encoders and Control Hub IMU for position. */
public class MecanumLocalizer implements Localizer {
    private final MecanumOdometry odometry;
    private MotionState motionState;

    public MecanumLocalizer(HardwareMap hardwareMap) {
        odometry = new MecanumOdometry(hardwareMap,
                motor(hardwareMap, "frontLeft", DcMotorSimple.Direction.REVERSE),
                motor(hardwareMap, "frontRight", DcMotorSimple.Direction.REVERSE),
                motor(hardwareMap, "backLeft", DcMotorSimple.Direction.REVERSE),
                motor(hardwareMap, "backRight", DcMotorSimple.Direction.FORWARD));
        update();
    }

    // Same directions as Constants.drivetrainConfig. They also set which way the encoders count.
    private static DcMotor motor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        return motor;
    }

    @Override
    public void update() {
        MecanumOdometry.Pose pose = odometry.update();
        MecanumOdometry.Pose velocity = odometry.getVelocity();
        motionState = MotionState.ofVelocity(
                new Pose(pose.x, pose.y, Math.toRadians(pose.h)),
                new Velocity(velocity.x, velocity.y, Math.toRadians(velocity.h)));
    }

    @Override
    public MotionState state() { return motionState; }

    @Override
    public void setPose(Pose pose) {
        odometry.setPose(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        motionState = motionState.withPose(pose);
    }

    @Override
    public void reset() { setPose(Pose.zero()); }
}
