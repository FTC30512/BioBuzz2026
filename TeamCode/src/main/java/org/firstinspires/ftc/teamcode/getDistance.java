package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "getDistance", group = "Vision")
public class getDistance extends LinearOpMode {
    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        DcMotor integration = hardwareMap.get(DcMotor.class, "Integration");
        DcMotorEx counterRoller = hardwareMap.get(DcMotorEx.class, "counterRoller");

        CRServo leftCR, rightCR;

        // Changed to RUN_USING_ENCODER so setVelocity() and your PIDF values actually work
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");
        double Kp = 250.0, Ki = 0.0, Kd = 1, Kf = 14.1;
        shooter.setVelocityPIDFCoefficients(250, 0, 1, 14.1);
        counterRoller.setVelocityPIDFCoefficients(Kp, Ki, Kd, Kf);

        limelight.pipelineSwitch(1);
        limelight.start();

        telemetry.addData("Status", "Initialized. Waiting for start...");
        telemetry.update();

        double speed = 760;
        double ta=0;

        // Track the previous loop's button states
        boolean prevLeftBumper = false;
        boolean prevRightBumper = false;

        double shooter_speed;

        waitForStart();

        while (opModeIsActive()) {
            intake.setPower(-1);
            integration.setPower(-1);
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                ta = result.getTa();
                telemetry.addData("Target Area (ta)", "%.2f%%", ta);
            } else {
                telemetry.addData("Limelight", "No Target Detected");
            }


            // Read current bumper states
            boolean currLeftBumper = gamepad1.left_bumper;
            boolean currRightBumper = gamepad1.right_bumper;

            // Only change speed on the exact loop the button is pressed (false -> true)
            if (currLeftBumper && !prevLeftBumper) {
                speed -= 15;
            }
            if (currRightBumper && !prevRightBumper) {
                speed += 15;
            }

            // Save current states for the next loop
            prevLeftBumper = currLeftBumper;
            prevRightBumper = currRightBumper;

            if (gamepad1.right_trigger > 0.5) {
                shooter.setDirection(DcMotorSimple.Direction.REVERSE);

            }



            shooter.setVelocity(speed);
            counterRoller.setVelocity(speed+2500);

            leftCR.setPower(-1);
            rightCR.setPower(1);


            telemetry.addData("Shooter Speed", speed);
            telemetry.addData("Actual Velocity", shooter.getVelocity());
            telemetry.update();
        }

        // Stop polling when the OpMode ends
        limelight.stop();
    }
}
