package org.firstinspires.ftc.teamcode.TestPrograms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

//@TeleOp(name = "testShooter", group = "Main")
public class testShooter extends LinearOpMode {
    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        DcMotor integration = hardwareMap.get(DcMotor.class, "Integration");
        DcMotorEx counterRoller = hardwareMap.get(DcMotorEx.class, "counterRoller");

        CRServo leftCR, rightCR;

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
//        counterRoller.setDirection(DcMotorSimple.Direction.REVERSE);
        counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");
        double Kp = 250.0, Ki = 0.0, Kd = 1, Kf = 14.1;
        shooter.setVelocityPIDFCoefficients(250, 0, 1, 14.1);
        counterRoller.setVelocityPIDFCoefficients(3, 0, 0, 13.16);

        limelight.pipelineSwitch(1);
        limelight.start();

        telemetry.addData("Status", "Initialized. Waiting for start...");
        telemetry.update();

        double Shooterspeed = 1015;
        double CRSpeed = 1210;
        double offsetStep = 10;
        double ta = 0;

        boolean prevLeftBumper = false;
        boolean prevRightBumper = false;
        boolean prevDpadUp = false;
        boolean prevDpadDown = false;

        waitForStart();

        while (opModeIsActive()) {
            intake.setPower(-1);
            if (gamepad1.a){
                integration.setPower(-0.8);
            }
            else {
                integration.setPower(0);
            }
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                ta = result.getTa();
                telemetry.addData("Target Area (ta)", "%.2f%%", ta);
            } else {
                telemetry.addData("Limelight", "No Target Detected");
            }

            boolean currLeftBumper = gamepad1.left_bumper;
            boolean currRightBumper = gamepad1.right_bumper;
            boolean currDpadUp = gamepad1.dpad_up;
            boolean currDpadDown = gamepad1.dpad_down;

            if (currLeftBumper && !prevLeftBumper) {
                Shooterspeed -= offsetStep;
            }
            if (currRightBumper && !prevRightBumper) {
                Shooterspeed += offsetStep;
            }
            if (currDpadUp && !prevDpadUp) {
                CRSpeed += offsetStep;
            }
            if (currDpadDown && !prevDpadDown) {
                CRSpeed -= offsetStep;
            }

            prevLeftBumper = currLeftBumper;
            prevRightBumper = currRightBumper;
            prevDpadUp = currDpadUp;
            prevDpadDown = currDpadDown;

            if (gamepad1.right_trigger > 0.5) {
                shooter.setDirection(DcMotorSimple.Direction.REVERSE);
            }

            shooter.setVelocity(Shooterspeed);
            counterRoller.setVelocity(CRSpeed);

            leftCR.setPower(-1);
            rightCR.setPower(1);

            telemetry.addData("Shooter Set Speed", Shooterspeed);
            telemetry.addData("Actual Shooter Actual Velocity", shooter.getVelocity());
            telemetry.addData("Counter Roller Set Speed", CRSpeed);
            telemetry.addData("Counter Roller Actual Velocity", counterRoller.getVelocity());
            telemetry.update();
        }

        limelight.stop();
    }
}