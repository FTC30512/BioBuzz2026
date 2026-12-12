package org.firstinspires.ftc.teamcode.TestPrograms;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


//@TeleOp
public class TestMotorANDServo extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        double Kp = 255.0, Ki = 0.0, Kd = 0.0, Kf = 11.62;

        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotor integration = hardwareMap.get(DcMotor.class, "Integration");
        CRServo leftCR = hardwareMap.get(CRServo.class, "leftCR");
        CRServo rightCR = hardwareMap.get(CRServo.class, "rightCR");
        Servo leftDolphin  = hardwareMap.get(Servo.class, "leftDolphin");
        Servo rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");
        shooter.setVelocityPIDFCoefficients(Kp, Ki, Kd, Kf);

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        leftDolphin.setPosition(0);
        rightDolphin.setPosition(0);
        telemetry.addLine("Set Dolphin to UP");
        boolean dolphinUp = true;

        while (opModeIsActive()) {
            telemetry.addData("Dolphin flap is ", ((dolphinUp)? "UP":"DOWN"));
            telemetry.addData("leftDolphin: ", leftDolphin.getPosition());
            telemetry.addData("rightDolphin: ", rightDolphin.getPosition());

            if (gamepad1.right_trigger > 0.5) {
                if (dolphinUp) {
                    // lower dolphin
                    leftDolphin.setPosition(0);
                    rightDolphin.setPosition(0);
                    dolphinUp = false;
                    telemetry.addLine("Lowering Dolphin");
                } else {
                    // lift dolphin
                    leftDolphin.setPosition(0.5);
                    rightDolphin.setPosition(0.5);
                    dolphinUp = true;
                    telemetry.addLine("Lifting Dolphin");
                }
            }
            telemetry.update();
        }
    }
}
