package org.firstinspires.ftc.teamcode.V2.Robot;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {
    DcMotorImplEx podA0;
    DcMotorImplEx podA1;
    DcMotorImplEx podB0;
    DcMotorImplEx podB1;
    SparkFunOTOS otos;
    SparkFunOTOS.Pose2D pose2D;

    public Drive(HardwareMap hardwareMap){
        podA0 = hardwareMap.get(DcMotorImplEx.class, "podA0");
        podA1 = hardwareMap.get(DcMotorImplEx.class, "podA1");
        podB0 = hardwareMap.get(DcMotorImplEx.class, "podB0");
        podB1 = hardwareMap.get(DcMotorImplEx.class, "podB2");

        otos = hardwareMap.get(SparkFunOTOS.class, "otos");
        otos.setAngularScalar(1.0256394205112143);
        otos.setLinearScalar(1.054666901);
    }

    public SparkFunOTOS.Pose2D getPose2D(){
        return pose2D;
    }
}
