package org.firstinspires.ftc.teamcode.pedro.Autonomous.Blue2;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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

@Autonomous(name = "Blue2", group = "Blue2")
public class Blue2 extends LinearOpMode {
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
    private boolean hiveTipped = false;
    private boolean done_execute = false;
    private boolean done_auto = false;
    private Pose currentPose;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean forceParked = false;
    //Poses
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(84, 9, 90);
    private final Pose shoot2 = poseFactory.of(84, 18, 90);
    private final Pose start_shoot2CP = poseFactory.of(78.889, 24.6596, 0);
    private final Pose blueFlower1Start = poseFactory.of(94.5, 22.5, 270);
    private final Pose blueFlower1End = poseFactory.of(94.5, 15.5, 270);
    private final Pose home = poseFactory.of(131, 23, 180);

    private void doneAuto(){ done_auto = true;}
    // Commands
    private void dontShoot() {
        leftCR.setPower(0);
        rightCR.setPower(0);
        integration.setPower(0);
    }
    public void lowerDolphin() {
        leftDolphin.setPosition(0.95);
        rightDolphin.setPosition(0.675);
    }

    public void liftDolphin() {
        leftDolphin.setPosition(0.6);
        rightDolphin.setPosition(0);
    }

    // --- Shooting method ---
    public void shoot() {
        leftCR.setPower(-1);
        rightCR.setPower(1);
        integration.setPower(-1);
    }
    public void waitForTip() {
        while (!hiveTipped) {
            telemetry.addData("Runtime: ", getRuntime());
            telemetry.addData("Match Timer in Seconds: ", matchTimer.seconds());
            llResult = limelight.getLatestResult();
            if (llResult != null && llResult.isValid()) {
                if (!llResult.getFiducialResults().isEmpty()) {
                    telemetry.addLine("Hive tip detected!");
                    telemetry.update();
                    hiveTipped = true;
                }
            } else {
                telemetry.addLine("Waiting for tip...");
                telemetry.update();
            }
            if ((!forceParked && getRuntime() >= 25.0) || done_auto) {
                Scheduler.reset();
                Scheduler.schedule(goHome());
                telemetry.addLine("ABORTING");
                telemetry.update();
                forceParked = true;
                break;
            }
        }
    }
    // Autonomous Routines
    public Command Start() {
        return sequential(
                instant(this::liftDolphin),
                //prepare to shoot
                follow(follower, start_shoot2()),
                //wait for hive to tip
                instant(this::waitForTip),
                waitMs(1000),
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                //collect blueFlower1
                follow(follower, shoot2_blueFlower1Start()),
                instant(this::lowerDolphin),
                waitMs(1000),
                follow(follower, blueFlower1Start_blueFlower1End()),
                waitMs(LOWER_DOLPHIN_TIME_MS),
                follow(follower, blueFlower1End_blueFlower1Start()),
                waitMs(100),
                instant(this::liftDolphin),
                //return to shoot position
                follow(follower, blueFlower1Start_shoot2()),
                waitMs(100),
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                follow(follower, goToHome()),
                waitMs(100)
        );
    }
    public Command goHome(){
        return sequential(
                //shoot
                follow(follower, goToHome())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(1);
        limelight.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        currentPose = follower.pose();

        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");
        leftDolphin = hardwareMap.get(Servo.class, "leftDolphin");
        rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");
        leftDolphin.setDirection(Servo.Direction.REVERSE);
        intake = hardwareMap.get(DcMotor.class, "Intake");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        counterRoller = hardwareMap.get(DcMotorEx.class, "counterRoller");
        integration = hardwareMap.get(DcMotor.class, "Integration");

        counterRoller.setVelocityPIDFCoefficients(3, 0, 0, 14.78);
        counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setVelocityPIDFCoefficients(250, 0, 1,  14.1);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

        if (shooter != null && counterRoller != null){

            shooter.setVelocity(SHOOTER_VELOCITY);
            counterRoller.setVelocity(COUNTER_VELOCITY);

            while (Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY) > 80 && Math.abs(counterRoller.getVelocity() - COUNTER_VELOCITY) > 80){
                sleep(10);
            }
        }

        while (opModeIsActive()) {
            telemetry.addData("Runtime: ", getRuntime());
            llResult = limelight.getLatestResult();
            currentPose = follower.pose();

            intake.setPower(-1);

            follower.update();
            Scheduler.execute();

            if ((!forceParked && getRuntime() >= 25.0) || done_auto) {
                Scheduler.reset();
                telemetry.addLine("Start ABORTING");
                Scheduler.schedule(goHome());
                telemetry.addLine("Done ABORTING");
                telemetry.update();
                forceParked = true;
            }
            telemetry.update();
        }
    }

    //Paths
    public Path start_shoot2() {
        return Paths.curve(start, start_shoot2CP, shoot2).linear(start, shoot2);
    }
    public Path shoot2_blueFlower1Start() {
        return Paths.line(shoot2, blueFlower1Start).linear(shoot2, blueFlower1Start);
    }
    public Path blueFlower1Start_blueFlower1End() {
        return Paths.line(blueFlower1Start, blueFlower1End).linear(blueFlower1Start, blueFlower1End);
    }
    public Path blueFlower1End_blueFlower1Start() {
        return Paths.line(blueFlower1End, blueFlower1Start).linear(blueFlower1End, blueFlower1Start);
    }
    public Path blueFlower1Start_shoot2() {
        return Paths.line(blueFlower1Start, shoot2).linear(blueFlower1Start, shoot2);
    }

    public Path goToHome(){
        return Paths.line(currentPose, home).linear(currentPose, home);
    }
}