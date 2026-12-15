package org.firstinspires.ftc.teamcode.V1.Teleop;

import android.util.Size;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.V1.Annotations.DEV;
import org.firstinspires.ftc.teamcode.V1.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.V1.Robot.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.V1.Robot.ShooterSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name="FF-VisionCentric-Telemetric", group="Telemetric")
@DEV
public class FF_VCentric_LinearOp extends OpMode {
    private DcMotor frontLeft = null;
    private DcMotor frontRight = null;
    private DcMotor backLeft = null;
    private DcMotor backRight = null;
    private SparkFunOTOS otos;
    SparkFunOTOS.Pose2D pos;
    SparkFunOTOS.Status otosStatus;
    private AprilTagProcessor tagProcessor;
    private VisionPortal tagPortal;

    AutoAim autoAim;
    ShooterSubsystem shooter;
    IntakeSubsystem intake;
    //Drive drive;
    double robotYaw;
    //FlowerSubsystem flowerSubsystem = null;

    private boolean drivetrainModeFieldCentric = false;
    boolean autoAiming = false;
    double rotate;
    boolean isBlue;
    double ANGULAR_SCALAR;
    double LINEAR_SCALAR;
    boolean intakePower;
    boolean shooterPower;
    // Initial hold gains: tune on the robot (inches, degrees, and motor power).
    private static final double HOLD_LINEAR_KP = 0.04;
    private static final double HOLD_HEADING_KP = 0.02;
    private static final double HOLD_MAX_POWER = 0.35;
    private static final double HOLD_STICK_CANCEL = 0.15;
    private boolean holdingPosition = false;
    private boolean previousA = false;
    private double holdX, holdY, holdHeading;
    @Override
    public void init() {
        //flowerSubsystem = new FlowerSubsystem(hardwareMap);

        frontLeft = hardwareMap.get(DcMotorImplEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorImplEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorImplEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorImplEx.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);



        otos = hardwareMap.get(SparkFunOTOS.class, "otos");
        otos.begin();

        if (!otos.begin()) {
            telemetry.addLine("otos not started");
        }

        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.DEGREES);

        // Match the calibrated mounting and scalars used by the autonomous localizer.
        otos.setOffset(new SparkFunOTOS.Pose2D(1.0933463029035433, -6.397878091166339, -90));
        otos.setLinearScalar(1.054666901);
        otos.setAngularScalar(1.0256394205112143);

        otos.calibrateImu();
        otos.resetTracking();


        tagProcessor = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .build();


        tagPortal = new VisionPortal.Builder()
                .addProcessor(tagProcessor)
                .enableLiveView(true)
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 400))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();

         autoAim = new AutoAim(tagProcessor);
         shooter = new ShooterSubsystem(hardwareMap);
         intake = new IntakeSubsystem(hardwareMap);
         //drive = new Drive(hardwareMap);

         shooter.MOTOR_VELOCITY = 650;
        /*
          Weaver.setConfig(new PathConfig()
                .intakeWidth(4)
                .robotWidth(12)
                .robotHeight(16.0)
                .clearance(1)
                .smoothing(true));
         */


    }

    @Override
    public void init_loop() {
        if (gamepad1.a){
            drivetrainModeFieldCentric = !drivetrainModeFieldCentric;
        }
        if (gamepad1.b){
            isBlue = !isBlue;
        }
    }

    @Override
    public void start(){
        // Do not treat an A button held during INIT as a new press.
        previousA = gamepad1.a;

    }
/*

 */
    @Override
    public void loop(){

        rotate = gamepad1.right_stick_x;

        otosStatus = otos.getStatus();
        pos = otos.getPosition();
        robotYaw = pos.h;

        telemetry.addLine("Drivetrain Data ↓");
        telemetry.addData("Front Left Pos: ", frontLeft.getCurrentPosition());
        telemetry.addData("Front Right Pos:", frontRight.getCurrentPosition());
        telemetry.addData("Back Left Pos: ", backLeft.getCurrentPosition());
        telemetry.addData("Right Back Pos: ", backRight.getCurrentPosition());
        telemetry.addData("Is robot oriented? ", drivetrainModeFieldCentric);

        telemetry.addLine("Sparkfun OTOS Data ↓");
        telemetry.addData("Otos Depth Warning: ", otosStatus.warnOpticalTracking);
        telemetry.addData("Otos Tilt Warning", otosStatus.warnTiltAngle);
        telemetry.addData("Otos Laser error: ", otosStatus.errorLsm);
        telemetry.addData("Otos Tracking Loss Error: ", otosStatus.errorPaa);
        telemetry.addData("Otos Linear Scalar: ", otos.getLinearScalar());
        telemetry.addData("Otos Angular Scalar: ", otos.getAngularScalar());

        telemetry.addLine("Pose Data ↓");
        telemetry.addData("Otos X Pos: ", pos.x);
        telemetry.addData("Otos Y Pos: ", pos.y);
        telemetry.addData("Otos θ", pos.h);
        telemetry.addData("Otos Velocity", otos.getVelocity());

        telemetry.addLine("Vision Data ↓");
        telemetry.addLine("idk I didnt do ts yet");

        telemetry.addData("Blue Alliance selected? ", isBlue);

        boolean aPressed = gamepad1.a && !previousA;
        previousA = gamepad1.a;
        boolean manualInput = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > HOLD_STICK_CANCEL
                || Math.abs(gamepad1.right_stick_x) > HOLD_STICK_CANCEL;
        boolean trackingFault = otosStatus.errorLsm || otosStatus.errorPaa
                || !Double.isFinite(pos.x) || !Double.isFinite(pos.y) || !Double.isFinite(pos.h);
        if (aPressed) {
            holdingPosition = !holdingPosition && !manualInput && !trackingFault;
            if (holdingPosition) {
                holdX = pos.x;
                holdY = pos.y;
                holdHeading = pos.h;
            }
        }
        if (holdingPosition && trackingFault) {
            holdingPosition = false;
            drive(0, 0, 0);
        } else if (holdingPosition && !manualInput) {
            double dx = holdX - pos.x;
            double dy = holdY - pos.y;
            double heading = Math.toRadians(pos.h);
            // OTOS field X is forward and Y is left at zero heading.
            double forward = HOLD_LINEAR_KP * (dx * Math.cos(heading) + dy * Math.sin(heading));
            double right = -HOLD_LINEAR_KP * (-dx * Math.sin(heading) + dy * Math.cos(heading));
            double turn = -HOLD_HEADING_KP * AngleUnit.normalizeDegrees(holdHeading - pos.h);
            double maxWheel = Math.max(Math.max(Math.abs(forward + right + turn),
                    Math.abs(forward - right - turn)), Math.max(Math.abs(forward - right + turn),
                    Math.abs(forward + right - turn)));
            double scale = Math.max(1.0, maxWheel / HOLD_MAX_POWER);
            drive(forward / scale, right / scale, turn / scale);
        } else {
            holdingPosition = false;
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }
        telemetry.addData("Position hold", holdingPosition ? "ON" : "OFF");
        if (holdingPosition) {
            telemetry.addData("Hold error X / Y (in)", "%.2f / %.2f", holdX - pos.x, holdY - pos.y);
            telemetry.addData("Hold heading error (deg)", "%.1f",
                    AngleUnit.normalizeDegrees(holdHeading - pos.h));
        }
        if (trackingFault) telemetry.addLine("Position hold unavailable: OTOS tracking error");



        telemetry.update();
    }



    public void drive(double forward, double right, double rotate) {
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double maxPower = 1.0;
        double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeft.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRight.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeft.setPower(maxSpeed * (backLeftPower / maxPower));
        backRight.setPower(maxSpeed * (backRightPower / maxPower));
    }
}
