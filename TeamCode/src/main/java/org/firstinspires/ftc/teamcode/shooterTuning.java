package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class shooterTuning extends OpMode {

    public DcMotorEx shooter;
    public double highVelocity = 760+1000;
    public double lowVelocity = 0;


    double currentTargetVelocity = highVelocity;
    // Start with a non-zero F estimate so the motor has baseline drive
    double F = 10.0;
    double P = 1.0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    int stepIdx = 1;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = hardwareMap.get(DcMotorEx.class, "counterRoller");
//        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(P, 0, 1,  F);
    }

    @Override
    public void loop() {
        boolean pidChanged = false;

        if (gamepad1.right_bumper){
            currentTargetVelocity = lowVelocity;
        }

        if (gamepad1.left_bumper){
            currentTargetVelocity = highVelocity;
        }

        if (gamepad1.bWasPressed()) {
            stepIdx = (stepIdx + 1) % stepSizes.length;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            F += stepSizes[stepIdx];
            pidChanged = true;
        }
        if (gamepad1.dpadRightWasPressed()) {
            F -= stepSizes[stepIdx];
            pidChanged = true;
        }
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIdx];
            pidChanged = true;
        }
        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIdx];
            pidChanged = true;
        }

        if (pidChanged) {
            shooter.setVelocityPIDFCoefficients(P, 0, 0, F);
        }

        shooter.setVelocity(currentTargetVelocity);

        double currVelocity = shooter.getVelocity();
        double error = currentTargetVelocity - currVelocity;

        telemetry.addData("Target Velocity", currentTargetVelocity);
        telemetry.addData("Current Velocity", currVelocity);
        telemetry.addData("Error", error);
        telemetry.addLine("--------------------------------");
        telemetry.addData("Tuning P", P);
        telemetry.addData("Tuning F", F);
        telemetry.addData("Step Size", stepSizes[stepIdx]);
        telemetry.update();
    }
}