package org.firstinspires.ftc.teamcode.V1.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.V1.Robot.Drive;
import org.firstinspires.ftc.teamcode.V1.Robot.MecanumOdometry;

@Autonomous(name = "Forward One Tile", group = "test")
public class ForwardOneTile extends LinearOpMode {
    @Override
    public void runOpMode() {
        Drive drive = new Drive(this);

        waitForStart();
        if (opModeIsActive()) {
            MecanumOdometry.Pose start = drive.getPose();
            int[] startTicks = drive.getWheelTicks();
            double startTime = getRuntime();
            drive.driveTiles(1);
            double seconds = getRuntime() - startTime;

            // Keep showing the result until STOP.
            while (opModeIsActive()) {
                MecanumOdometry.Pose pose = drive.getPose();
                int[] ticks = drive.getWheelTicks();
                telemetry.addData("Result", drive.getResult());
                telemetry.addData("Move time (s)", "%.2f", seconds);
                telemetry.addData("Start pose", "x %.1f  y %.1f  h %.1f", start.x, start.y, start.h);
                telemetry.addData("Pose now", "x %.1f  y %.1f  h %.1f", pose.x, pose.y, pose.h);
                // All four should be positive and similar after driving forward.
                telemetry.addData("Front ticks", "left %d  right %d",
                        ticks[0] - startTicks[0], ticks[1] - startTicks[1]);
                telemetry.addData("Back ticks", "left %d  right %d",
                        ticks[2] - startTicks[2], ticks[3] - startTicks[3]);
                telemetry.update();
                sleep(50);
            }
        }
    }
}
