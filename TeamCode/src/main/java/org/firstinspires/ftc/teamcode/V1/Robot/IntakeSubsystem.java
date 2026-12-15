package org.firstinspires.ftc.teamcode.V1.Robot;

import static android.os.SystemClock.sleep;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class IntakeSubsystem {
    HardwareMap hwMap;
    DcMotorImplEx intakeMotor;
    ServoImplEx controlServo;
    float intakeAmps;
    static final double MOTOR_VELOCITY = 100;
    static final double IDLE_VELOCITY = 15;
    static final int SLEEP_TIME_MS = 10;
    static final double CONTROL_ARM_UP = 0.35;
    public IntakeSubsystem(HardwareMap hardwareMap){
        hwMap = hardwareMap;

        intakeMotor = hwMap.get(DcMotorImplEx.class, "intakeMotor");
        controlServo = hwMap.get(ServoImplEx.class, "controlServo");

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void spinUp(){
        intakeMotor.setVelocity(MOTOR_VELOCITY, AngleUnit.DEGREES);
        controlServo.setPosition(CONTROL_ARM_UP);
    }

    public void spinDown(){
        intakeMotor.setVelocity(IDLE_VELOCITY);
    }

    public void reject(){
        intakeMotor.setVelocity(-180, AngleUnit.DEGREES);
    }

}
