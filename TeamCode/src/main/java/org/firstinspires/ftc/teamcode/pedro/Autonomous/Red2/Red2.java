package org.firstinspires.ftc.teamcode.pedro.Autonomous.Red2;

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

@Autonomous(name = "Red2", group = "Red2")
public class Red2 extends LinearOpMode {
    private Follower follower;
    Limelight3A limelight;
    private LLResult llResult;
    // Motors & Servos
    private DcMotor intake, integration;
    private DcMotorEx shooter;
    private CRServo leftCR, rightCR;
    private Servo leftDolphin, rightDolphin;
    // Important Constants
    private static final double SHOOTER_VELOCITY = 1350;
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
    private final Pose shoot1 = poseFactory.of(84, 123, 270);
    private final Pose shoot2 = poseFactory.of(84, 18, 90);
    private final Pose start_shoot2CP = poseFactory.of(78.889, 24.6596, 0);
    private final Pose blueFlower1Start = poseFactory.of(94.5, 22.5, 270);
    private final Pose blueFlower1End = poseFactory.of(94.5, 15.5, 270);
    private final Pose home = poseFactory.of(131, 46, 180);
    private final Pose midwaygoinghome = poseFactory.of(84, 54, 270);
    private final Pose midwaypoint_homeCP = poseFactory.of(80, 16, 0);
    private final Pose shoot2_homeCP = poseFactory.of(114, 44, 0);

    private void doneAuto(){ done_auto = true;}    
    // Commands
    private void dontShoot() {
        leftCR.setPower(0);
        rightCR.setPower(0);
        integration.setPower(0);
    }

    public void lowerDolphin(){
        rightDolphin.setPosition(0.95);
        leftDolphin.setPosition(0.05);
    }
    public void liftDolphin(){
        rightDolphin.setPosition(0.65);
        leftDolphin.setPosition(0.45);
    }

    // --- Shooting method ---
    public void shoot() {
        leftCR.setPower(-1);
        rightCR.setPower(1);
        integration.setPower(1);
    }
    public void waitForTip() {
        hiveTipped = false;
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
                Scheduler.schedule(Shoot1ToHome());
                telemetry.addLine("ABORTING");
                telemetry.update();
                forceParked = true;
                done_execute = false;
                break;
            }
        }
    }
    public Command ShootAtPosition(){
        //Just Shoot
        return sequential(
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                instant(this::doneAuto)
        );
    }
    public Command ShootOtherSide() {
        return sequential(
                // shoot on other side to tip hive
                follow(follower, goToShoot1()),
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                instant(this::doneAuto)
        );
    }
    public void doneExecute() {
        done_execute = true;
    }
    // Autonomous Routines
    public Command Start() {
        return sequential(
                instant(this::liftDolphin),
                //prepare to shoot
                follow(follower, start_shoot2()),
                //wait for hive to tip
                waitMs(10000),
                //instant(this::waitForTip),
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                //collect blueFlower1
                follow(follower, shoot2_blueFlower1Start()),
                instant(this::lowerDolphin),
                follow(follower, blueFlower1Start_blueFlower1End()),
                waitMs(LOWER_DOLPHIN_TIME_MS),
                follow(follower, blueFlower1End_blueFlower1Start()),
                instant(this::liftDolphin),
                //return to shoot position
                follow(follower, blueFlower1Start_shoot2()),
                instant(this::doneExecute)
        );
    }
    public Command ShootAndGoHome(){
        return sequential(
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                // do waitForTip() again to make sure opponent didn't alerady
                follow(follower, shoot2_home())
        );
    }
    public Command Shoot1ToHome(){
        return sequential(
                //shoot
                follow(follower, shoot1_midway()),
                //return to shoot position
                follow(follower, midway_home())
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

        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");
        leftDolphin = hardwareMap.get(Servo.class, "leftDolphin");
        rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");
        leftDolphin.setDirection(Servo.Direction.REVERSE);
        intake = hardwareMap.get(DcMotor.class, "Intake");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        shooter.setVelocityPIDFCoefficients(Kp, Ki, Kd, Kf);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        integration = hardwareMap.get(DcMotor.class, "Integration");

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();
        resetRuntime();
		matchTimer.reset();
        schedule(Start());

        while (opModeIsActive()) {
            telemetry.addData("Runtime: ", getRuntime());
            telemetry.addData("Match Timer: ", matchTimer.seconds());
            llResult = limelight.getLatestResult();
            currentPose = follower.pose();
//            telemetry.addLine("Runtime: " + getRuntime());
            intake.setPower(-1);
            shooter.setVelocity(SHOOTER_VELOCITY);

            follower.update();
            Scheduler.execute();
            telemetry.addLine("Still executing the Start");

            if ((!forceParked && getRuntime() >= 25.0) || done_auto) {
                Scheduler.reset();
                Scheduler.schedule(Shoot1ToHome());
                telemetry.addLine("ABORTING");
                telemetry.update();
                forceParked = true;
                done_execute = false;
            }

            if (done_execute) {
                telemetry.update();
                done_execute = false;
                telemetry.addLine("Loaded");
                if (llResult != null && llResult.isValid()) {
                    if (!llResult.getFiducialResults().isEmpty()) {
                        telemetry.addLine("No Second Hive Tip Yet");
                        Scheduler.schedule(ShootAtPosition());
                    }
                } else {
                    telemetry.addLine("Hive Tip Identified");
                    telemetry.addLine("Going to Other Side for Shooting");
                    Scheduler.schedule(ShootOtherSide());
                }
            }
//
//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("heading", follower.pose().heading());
//
//            if (follower.currentPath() != null) {
//                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
//                telemetry.addData("Path number", follower.pathIndex());
//            }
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
    public Path shoot2_home() {
        return Paths.curve(shoot2, shoot2_homeCP, home).linear(shoot2, home);
    }
    public Path shoot1_midway(){
        return Paths.line(shoot1, midwaygoinghome).linear(shoot1, midwaygoinghome);
    }
    public Path midway_home(){
        return Paths.curve(midwaygoinghome, midwaypoint_homeCP, home).linear(midwaygoinghome, home);
    }
    public Path goToShoot1(){
        return Paths.line(currentPose, shoot1).linear(currentPose, shoot1);
    }
}
