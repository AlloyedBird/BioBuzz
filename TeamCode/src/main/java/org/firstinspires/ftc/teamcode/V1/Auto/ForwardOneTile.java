package org.firstinspires.ftc.teamcode.V1.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.V1.Robot.Drive;

@Autonomous(name = "Forward One Tile", group = "test")
public class ForwardOneTile extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Keep the robot still while Drive calibrates the OTOS during initialization.
        Drive drive = new Drive(this);

        waitForStart();
        if (opModeIsActive()) {
            drive.driveTiles(1);
        }
    }
}
