package org.firstinspires.ftc.teamcode.V1.Robot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.mockito.MockedConstruction;

import static org.junit.Assert.assertEquals;
import static org.mockito.Mockito.*;

public class MecanumOdometryTest {
    private final double[] wheelInches = new double[4];  // Front left, front right, back left, back right
    private double yaw = 170;  // The hub's yaw is rarely zero when an OpMode starts
    private MecanumOdometry odometry;

    // The real class needs Android's matrix code, which desktop tests don't have.
    private MockedConstruction<RevHubOrientationOnRobot> orientation;

    @After public void tearDown() { orientation.close(); }

    @Before public void setUp() {
        orientation = mockConstruction(RevHubOrientationOnRobot.class);
        HardwareMap hardware = mock(HardwareMap.class);
        IMU imu = mock(IMU.class);
        when(hardware.get(IMU.class, "imu")).thenReturn(imu);
        when(imu.initialize(any())).thenReturn(true);
        when(imu.getRobotYawPitchRollAngles()).thenAnswer(
                call -> new YawPitchRollAngles(AngleUnit.DEGREES, yaw, 0, 0, 0));
        DcMotor[] motors = new DcMotor[4];
        for (int i = 0; i < 4; i++) {
            final int wheel = i;
            final int sign = i == 1 && MecanumOdometry.FRONT_RIGHT_ENCODER_REVERSED ? -1 : 1;
            motors[i] = mock(DcMotor.class);
            when(motors[i].getCurrentPosition()).thenAnswer(
                    call -> sign * (int) Math.round(1000 + wheelInches[wheel] * MecanumOdometry.TICKS_PER_INCH));
        }
        odometry = new MecanumOdometry(hardware, motors[0], motors[1], motors[2], motors[3]);
    }

    /** Uses the same wheel mixing as Drive.setPowers(). */
    private void move(double forward, double left, double turnInches) {
        wheelInches[0] += forward - left - turnInches;
        wheelInches[1] += forward + left + turnInches;
        wheelInches[2] += forward + left - turnInches;
        wheelInches[3] += forward - left + turnInches;
        odometry.update();
    }

    private void assertPose(double x, double y, double h) {
        assertEquals("x", x, odometry.getPose().x, 0.1);
        assertEquals("y", y, odometry.getPose().y, 0.1);
        assertEquals("h", h, odometry.getPose().h, 0.01);
    }

    @Test public void startsAtZeroAndTracksForwardAndLeft() {
        assertPose(0, 0, 0);
        move(24, 0, 0);
        assertPose(24, 0, 0);
        move(0, 24, 0);
        assertPose(24, 24, 0);
    }

    @Test public void turningInPlaceOnlyChangesHeadingAcrossTheWrap() {
        yaw = -100;  // 90 degrees left of 170
        move(0, 0, 12);
        assertPose(0, 0, 90);
        move(24, 0, 0);
        assertPose(0, 24, 90);
    }

    @Test public void setPoseIgnoresEarlierMovement() {
        wheelInches[0] = wheelInches[1] = wheelInches[2] = wheelInches[3] = 10;
        odometry.setPose(5, 6, 90);
        assertPose(5, 6, 90);
        move(10, 0, 0);
        assertPose(5, 16, 90);
    }
}
