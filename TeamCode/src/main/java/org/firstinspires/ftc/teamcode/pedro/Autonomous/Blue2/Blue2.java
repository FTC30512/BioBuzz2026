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
    private static final double SHOOTER_VELOCITY = 970;
    private static final double COUNTER_VELOCITY = 1160;

    private final double Kp = 255.0, Ki = 0.0, Kd = 0.0, Kf = 11.62;
    private static final long SHOOT_TIME_MS = 2000;
    private static final long COLLECT_FLOWER_TIME_MS = 3000;
    private static final long LOWER_DOLPHIN_TIME_MS = 1000;
    private boolean hiveTipped = false;
    private Pose currentPose;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean forceParked = false;
    //Poses
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(110, 9, 90);
    private final Pose shoot = poseFactory.of(110, 12, 113);
    //private final Pose start = poseFactory.of(83, 9, 90);
    //private final Pose shoot = poseFactory.of(83, 12, 90);
    private final Pose shoot_homeCP = poseFactory.of(83.44, 29.37, 0);
    private final Pose blueFlower1Start = poseFactory.of(94.5, 24.5, 270);
    private final Pose blueFlower1End = poseFactory.of(94.5, 18, 270);
    private final Pose blueFlower1Backup = poseFactory.of(94.5, 19, 270); // 1 inch back from End
    private final Pose shoot2 = poseFactory.of(116, 16, 125);
    private final Pose home = poseFactory.of(131, 23, 180);

    // Commands
    private void dontShoot() {
        leftCR.setPower(0);
        rightCR.setPower(0);
        integration.setPower(0);
    }

    public void lowerDolphin() {
        leftDolphin.setPosition(0.95);
        rightDolphin.setPosition(0.7);
    }

    public void liftDolphin() {
        leftDolphin.setPosition(0.58);
        rightDolphin.setPosition(0.05);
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
            if (!forceParked && getRuntime() >= 25.0) {
                forceParked = true;
                Scheduler.reset();
                Scheduler.schedule(goHome());
                telemetry.addLine("ABORTING");
                telemetry.update();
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
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                //collect blueFlower1
                follow(follower, shoot2_blueFlower1Start()),
                waitMs(200),
                instant(this::lowerDolphin),
                waitMs(1000),
                // First pass in
                follow(follower, blueFlower1Start_blueFlower1End()),
                waitMs(LOWER_DOLPHIN_TIME_MS),
                // Back up 1 inch and go back in to confirm all pollen is collected
                follow(follower, blueFlower1End_blueFlower1Backup()),
                follow(follower, blueFlower1Backup_blueFlower1End()),
                waitMs(500),
                // Pull back to start and lift
                follow(follower, blueFlower1End_blueFlower1Start()),
                waitMs(1000),
                instant(this::liftDolphin),
                waitMs(1000),
                //return to shoot position
                follow(follower, blueFlower1Start_shoot2()),
                waitMs(500),
                //shoot
                instant(this::shoot),
                waitMs(SHOOT_TIME_MS),
                instant(this::dontShoot),
                follow(follower, goToHome())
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
        intake.setPower(-1);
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

            follower.update();
            Scheduler.execute();

            if ((!forceParked && getRuntime() >= 25.0)) {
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
        return Paths.line(start, shoot).linear(start, shoot);
        //return Paths.curve(start, start_shoot2CP, shoot2).linear(start, shoot2);
    }
    public Path shoot2_blueFlower1Start() {
        return Paths.line(shoot, blueFlower1Start).linear(shoot, blueFlower1Start);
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

    public Path blueFlower1End_blueFlower1Backup() {
        return Paths.line(blueFlower1End, blueFlower1Backup).linear(blueFlower1End, blueFlower1Backup);
    }

    public Path blueFlower1Backup_blueFlower1End() {
        return Paths.line(blueFlower1Backup, blueFlower1End).linear(blueFlower1Backup, blueFlower1End);
    }
}