package org.firstinspires.ftc.teamcode.V1.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.V1.Robot.Drive;

@Autonomous(name = "Blue Park", group = "parking")
public class BluePark extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Start in E1 facing E2; remain still while the OTOS calibrates.
        Drive drive = new Drive(this);

        waitForStart();
        if (opModeIsActive()) {
            drive.driveTiles(1); // E1 to E2
            drive.strafeTiles(1); // E2 to F2
        }
    }
}
