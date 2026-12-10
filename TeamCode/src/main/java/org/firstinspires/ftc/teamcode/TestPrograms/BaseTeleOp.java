package org.firstinspires.ftc.teamcode.TestPrograms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.Movement;

@TeleOp(name = "Base TeleOp", group = "Test")
public class BaseTeleOp extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;
    private static final double RIGHT_SHOOTER_RPM = 1000;
    private static final double LEFT_SHOOTER_RPM = 3500;

    private DcMotor leftFront, rightfront, leftRear, rightRear, intake;
    private DcMotorEx rightShooter, leftShooter;
    private Movement movement;
    private IMU imu;

    @Override
    public void runOpMode() {
        leftFront    = hardwareMap.get(DcMotor.class, "leftFront");
        rightfront   = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear     = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear    = hardwareMap.get(DcMotor.class, "rightRear");
        intake       = hardwareMap.get(DcMotor.class, "intake");
        rightShooter = hardwareMap.get(DcMotorEx.class, "rightShooter");
        leftShooter  = hardwareMap.get(DcMotorEx.class, "leftShooter");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        rightfront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        rightShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        leftShooter.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightfront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize IMU for field-centric rotation
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        // Pass motors, gamepad, and telemetry into your Movement class
        movement = new Movement(leftFront, leftRear, rightfront, rightRear, gamepad1, telemetry);

        double rightShooterTargetTps = rpmToTicksPerSec(RIGHT_SHOOTER_RPM, TICKS_PER_REV);
        double leftShooterTargetTps = rpmToTicksPerSec(LEFT_SHOOTER_RPM, TICKS_PER_REV);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        imu.resetYaw();

        while (opModeIsActive()) {
            // Get robot heading from the IMU in radians
            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Run drive and intake
            movement.drive(botHeading);
            intake.setPower(1.0);

            // Set code to test different speeds
            double rightInc = rpmToTicksPerSec(100, TICKS_PER_REV);
            double leftInc = rpmToTicksPerSec(100, TICKS_PER_REV);

            if (gamepad1.right_trigger > 0.5) {
                rightShooter.setVelocity(rightShooterTargetTps + rightInc);
            }

            if (gamepad1.right_bumper) {
                rightShooter.setVelocity(rightShooterTargetTps - rightInc);
            }

            if (gamepad1.left_trigger > 0.5) {
                leftShooter.setVelocity(leftShooterTargetTps + leftInc);
            }

            if (gamepad1.left_bumper) {
                leftShooter.setVelocity(leftShooterTargetTps - leftInc);
            }

            double rightShooterRpm = ticksPerSecToRpm(rightShooter.getVelocity(), TICKS_PER_REV);
            double leftShooterRpm = ticksPerSecToRpm(leftShooter.getVelocity(), TICKS_PER_REV);

            // Start the shooters at the desired speed
            rightShooter.setVelocity(rightShooterRpm);
            leftShooter.setVelocity(leftShooterRpm);

            telemetry.addData("Heading", Math.toDegrees(botHeading));
            telemetry.addData("Intake", "Running");
            telemetry.addData("Right Shooter Speed (RPM)", "%.1f", rightShooterRpm);
            telemetry.addData("Left Shooter Speed (RPM)", "%.1f", leftShooterRpm);
            telemetry.update();
        }
    }

    private double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return (rpm / 60.0) * ticksPerRev;
    }

    private double ticksPerSecToRpm(double ticksPerSec, double ticksPerRev) {
        return (ticksPerSec / ticksPerRev) * 60.0;
    }
}