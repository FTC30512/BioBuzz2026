package org.firstinspires.ftc.teamcode.pedro.Autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "DoNothingAuto", group = "All Auto")
public class AllAuto_DoNothing extends LinearOpMode {
    private Follower follower;
    Limelight3A limelight;
    private LLResult llResult;
    // Motors & Servos
    private DcMotor intake, integration;
    private DcMotorEx shooter, counterRoller;
    private CRServo leftCR, rightCR;
    private Servo leftDolphin, rightDolphin;
    //     Important Constants
    private static final double SHOOTER_VELOCITY = 960;
    private static final double COUNTER_VELOCITY = 1160;

    private final double Kp = 255.0, Ki = 0.0, Kd = 0.0, Kf = 11.62;
    private static final long SHOOT_TIME_MS = 2000;
    private static final long COLLECT_FLOWER_TIME_MS = 3000;
    private static final long LOWER_DOLPHIN_TIME_MS = 1000;
    private Pose currentPose;
    private final ElapsedTime matchTimer = new ElapsedTime();//Poses
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(110, 9, 90);
    private final Pose home = poseFactory.of(131, 46, 180);

    // Commands

    public void lowerDolphin() {
        leftDolphin.setPosition(0.95);
        rightDolphin.setPosition(0.7);
    }

    public void liftDolphin() {
        leftDolphin.setPosition(0.58);
        rightDolphin.setPosition(0.05);
    }

    // Autonomous Routines
    public Command Start() {
        return sequential(
                follow(follower, goHomeImmediately())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(2);
        limelight.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        currentPose = follower.pose();

        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");
        leftDolphin = hardwareMap.get(Servo.class, "leftDolphin");
        rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        counterRoller = hardwareMap.get(DcMotorEx.class, "counterRoller");
        integration = hardwareMap.get(DcMotor.class, "Integration");

        counterRoller.setVelocityPIDFCoefficients(3, 0, 0, 14.78);
        counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setVelocityPIDFCoefficients(250, 0, 1,  14.1);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftDolphin.setDirection(Servo.Direction.REVERSE);

        telemetry.addLine("Ready");
        telemetry.update();

        while (opModeInInit()){
            if (gamepad1.a){
                intake.setPower(-1);
            } else {
                intake.setPower(0);
            }
        }
        waitForStart();
        resetRuntime();
        matchTimer.reset();
        schedule(Start());

        while (opModeIsActive()) {
            telemetry.addData("Runtime: ", getRuntime());
            llResult = limelight.getLatestResult();
            currentPose = follower.pose();

            follower.update();
            Scheduler.execute();
            telemetry.update();
        }
    }

    //Paths

    public Path goHomeImmediately() {
        return Paths.line(start, home).linear(start, home);
    }
}