package org.firstinspires.ftc.teamcode.V1.Robot;

import static android.os.SystemClock.sleep;

import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.V1.Annotations.DEV;

@DEV
public class ShooterSubsystem {
    HardwareMap hwMap;
    DcMotorImplEx shooterMotor;
    ServoImplEx gateServo;
    static final double MOTOR_VELOCITY = 50;
    static final double IDLE_VELOCITY = 15;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        hwMap = hardwareMap;

        shooterMotor = hwMap.get(DcMotorImplEx.class, "ShooterMotor");
        //shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        gateServo = hwMap.get(ServoImplEx.class, "gateServo");
    }
    // Spin up the flywheel motor with a ms count timeout and blocking
    // Blocking method
    public void spinUp(int timeoutMS){
        shooterMotor.setVelocity(MOTOR_VELOCITY, AngleUnit.DEGREES);
        for (ElapsedTime runtime = new ElapsedTime();
             shooterMotor.getVelocity(AngleUnit.DEGREES) != MOTOR_VELOCITY &&
                     runtime.milliseconds() < timeoutMS; sleep(10)){}

    }

    public void spinDown(){
        shooterMotor.setVelocity(IDLE_VELOCITY);
    }
    public void openGate(){
        gateServo.setPosition(0.3);
    }
    public void closeGate(){
        gateServo.setPosition(0);
    }
}
