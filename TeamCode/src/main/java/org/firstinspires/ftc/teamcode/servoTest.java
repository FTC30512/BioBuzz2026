package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class servoTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {


        Servo leftDolphin = hardwareMap.get(Servo.class, "leftDolphin");
        Servo rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");


        waitForStart();

        while (opModeIsActive()) {


            if (gamepad1.right_trigger>0.5) {
                leftDolphin.setPosition(0.8);
                rightDolphin.setPosition(0.2);
//                rightDolphin.setPosition(1);
//                leftDolphin.setPosition(0);
            } else{
                leftDolphin.setPosition(0.3);
                rightDolphin.setPosition(0.65);
                //rightDolphin.setPosition(0.65);
//                leftDolphin.setPosition(0.45);
            }
        }
    }
}
