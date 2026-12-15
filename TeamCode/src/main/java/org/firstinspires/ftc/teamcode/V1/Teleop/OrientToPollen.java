package org.firstinspires.ftc.teamcode.V1.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.V1.Robot.Drivetrain;
import org.firstinspires.ftc.teamcode.V1.Robot.Vision;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

@TeleOp(name = "Drive to Pollen", group = "Vision")
public class OrientToPollen extends LinearOpMode {
    private static final double CENTER_X = Vision.POLLEN_WIDTH / 2.0;
    private static final double DEADBAND_PX = 12;
    private static final double TURN_GAIN = 0.55;
    private static final double MAX_TURN = 0.25;
    private static final double TURN_SIGN = 1.0;

    // Read contour area during INIT with pollen centered at the desired pickup position.
    private static final int STOP_AREA_PX2 = 1;
    private static final int MIN_AREA_PX2 = 80;
    private static final double APPROACH_WINDOW_PX = 80;
    private static final double MAX_FORWARD = 0.23;
    private static final double CREEP_FORWARD = 0.25;

    @Override
    public void runOpMode() throws InterruptedException {
        Drivetrain drive = new Drivetrain(hardwareMap);
        Vision vision = new Vision(hardwareMap);
        try {
            vision.startPollenOnly();
            while (opModeInInit()) {
                ColorBlobLocatorProcessor.Blob pollen = vision.getLatestPollen();
                telemetry.addData("Pollen contour area (px²)", pollen == null ? 0 : pollen.getContourArea());
                telemetry.addData("Stop area (px²)", STOP_AREA_PX2);
                telemetry.update();
                sleep(20);
            }
            while (opModeIsActive()) {
                boolean arrived = false;
                ColorBlobLocatorProcessor.Blob pollen = vision.getLatestPollen();
                int area = pollen == null ? 0 : pollen.getContourArea();
                double forward = 0;
                double turn = 0;
                String state = "Waiting for pollen";
                if (!arrived && pollen != null && area >= MIN_AREA_PX2) {
                    double error = vision.getBlobCenter(pollen).x - CENTER_X;
                    double offset = Math.abs(error);
                    if (offset > DEADBAND_PX) {
                        turn = TURN_SIGN * Range.clip(TURN_GAIN * error / CENTER_X, -MAX_TURN, MAX_TURN);
                    }
                    state = "Aligning";
                    if (area >= STOP_AREA_PX2) {
                        arrived = offset <= DEADBAND_PX;
                    } else if (offset < APPROACH_WINDOW_PX) {
                        double sizeFactor = 1 - Math.sqrt((double) area / STOP_AREA_PX2);
                        double alignment = 1 - offset / APPROACH_WINDOW_PX;
                        forward = CREEP_FORWARD + (MAX_FORWARD - CREEP_FORWARD) * sizeFactor * alignment;
                        state = "Approaching";
                    }
                    telemetry.addData("Horizontal error (px)", "%.0f", error);
                }
                drive.driveRobotCentric(forward, 0, turn);
                telemetry.addData("State", arrived ? "Arrived" : state);
                telemetry.addData("Pollen contour area (px²)", area);
                telemetry.addData("Forward / turn", "%.2f / %.2f", forward, turn);
                telemetry.update();
                sleep(20);
            }
        } finally {
            drive.stop();
            vision.stopDetectors();
        }
    }
}
