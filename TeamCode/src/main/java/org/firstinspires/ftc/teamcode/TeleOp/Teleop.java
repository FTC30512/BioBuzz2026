package org.firstinspires.ftc.teamcode.TeleOp;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "TeleOp", group = "Main")
public class Teleop extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();

    private DcMotor leftFront, leftRear, rightFront, rightRear, intake, integration;
    private DcMotorEx shooter, counterRoller;
    private CRServo leftCR, rightCR;
    private Servo leftDolphin, rightDolphin;

    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private LLResult llResult;

    private Movement movement;

    private double headingZeroDeg = 0;
    private double headingTrimDeg = 0;
    private boolean prevB = false;

    private double pinpointOffset = 0;
    private boolean is_lowered = false;
    private double tag_offset = 0;
    private final Pose2D home = new Pose2D(DistanceUnit.INCH, 11, 96, AngleUnit.DEGREES, 0);
    private final Pose2D hive1 = new Pose2D(DistanceUnit.INCH, 58, 57, AngleUnit.DEGREES, 0);
    private final Pose2D hive2 = new Pose2D(DistanceUnit.INCH, 58, 85, AngleUnit.DEGREES, 0);

    private boolean lastLeftTrigger = false;

    private enum ShootState {
        IDLE,
        AIMING,
        SHOOTING
    }

    private ShootState shootState = ShootState.IDLE;
    private double targetHeadingDeg = 0;
    private double lastTurnError = 0;
    private ElapsedTime aimTimer = new ElapsedTime();
    private ElapsedTime settleTimer = new ElapsedTime();

    private static final double TURN_KP = 0.028;
    private static final double TURN_KD = 0.0025;
    private static final double MIN_TURN_POWER = 0.1;
    private static final double MAX_TURN_POWER = 1;
    private static final double AIM_TOLERANCE_DEG = 2;
    private int shooter_vel = 970;
    private boolean prevLeftBumper = false, prevRightBumper = false, calculated_distance = false;

    public void calculateShooterSpeed() {
        int temp_shoot;
        double distance = calculateDistance();
        if (distance < 50) {
            shooter_vel = (int) (950 - (50 - distance));
        } else if (distance >= 50 && distance < 60) {
            shooter_vel = (int) (950 + (distance - 50) * 3.5);
        } else if (distance >= 60 && distance < 70) {
            shooter_vel = (int) (985 + (distance - 60) * 7.5);
        } else if (distance >= 70 && distance < 80) {
            shooter_vel = (int) (1060 + (distance - 70) * 6.5);
        } else {
            shooter_vel = (int) (1125 + (distance - 80) * 8);
        }
    }

    @Override
    public void runOpMode() {
        initHardware();
        liftDolphin();

        movement = new Movement(leftFront, leftRear, rightFront, rightRear, gamepad1, telemetry);

        telemetry.addData("Pinpoint Status", pinpoint.getDeviceStatus());
        telemetry.addLine("Initialized. Press PLAY to start.");
        telemetry.update();
        gamepad1.rumble(500);

        waitForStart();

        if (shooter != null && counterRoller != null) {
            shooter.setVelocity(shooter_vel);
            counterRoller.setVelocity(1210);

            while (Math.abs(shooter.getVelocity() - shooter_vel) > 60 && Math.abs(counterRoller.getVelocity() - 1210) > 60) {
                sleep(10);
            }
        }

        while (opModeIsActive()) {
            pinpoint.update();
            //calculateShooterSpeed();
            shooter.setVelocity(shooter_vel);

            boolean currB = gamepad1.b;
            if (currB && !prevB) {
                resetHeading();
            }
            prevB = currB;

            if (gamepad1.dpadRightWasPressed()) {
                headingTrimDeg += 1.0;
            }

            if (gamepad1.dpadLeftWasPressed()) {
                headingTrimDeg -= 1.0;
            }

            if (gamepad1.x) {
                pinpoint.setPosition(
                        new Pose2D(
                                DistanceUnit.INCH,
                                6.25,
                                133.63,
                                AngleUnit.DEGREES,
                                0
                        )
                );
            }

            if (gamepad1.y) {
                intake.setPower(-1);
            } else {
                intake.setPower(1);
            }

            if (gamepad1.dpad_up) {
                intake.setPower(0);
            }

            limelight.updateRobotOrientation(getRawHeading());
            llResult = limelight.getLatestResult();

            boolean triggerPressed = gamepad1.right_trigger > 0.5;
            boolean directShootPressed = gamepad1.a;

            if (triggerPressed) {
                handleAutoAimAndShoot();
            } else if (directShootPressed) {
                shootState = ShootState.SHOOTING;
                leftCR.setPower(-1);
                rightCR.setPower(1);
                integration.setPower(-1);
                movement.drive(Math.toRadians(getHeading()));
            } else {
                shootState = ShootState.IDLE;
                leftCR.setPower(0);
                rightCR.setPower(0);
                integration.setPower(0);
                movement.drive(Math.toRadians(getHeading()));
            }

            boolean currentLeftTrigger = gamepad1.left_trigger > 0.5;
            if (currentLeftTrigger && !lastLeftTrigger) {
                if (is_lowered) {
                    liftDolphin();
                } else {
                    lowerDolphin();
                }
            }
            lastLeftTrigger = currentLeftTrigger;

            telemetry.addData("Pinpoint Status", pinpoint.getDeviceStatus());
            telemetry.addData("Shoot State", shootState);
            telemetry.addData("Current Heading", String.format("%.2f", getHeading()));
            telemetry.addData("Position: ", "[ %.2f, %.2f ]",
                    pinpoint.getPosition().getX(DistanceUnit.INCH),
                    pinpoint.getPosition().getY(DistanceUnit.INCH));
            telemetry.addData("Calculated angle: ", calculateHeading());
            telemetry.addData("Calculated Distance: ", calculateDistance());
            telemetry.addData("Shooter velocity: ", shooter_vel);
            telemetry.update();
        }
    }

    private void initHardware() {
        leftFront = hardwareMap.dcMotor.get("leftFront");
        leftRear = hardwareMap.dcMotor.get("leftRear");
        rightFront = hardwareMap.dcMotor.get("rightFront");
        rightRear = hardwareMap.dcMotor.get("rightRear");
        intake = hardwareMap.dcMotor.get("Intake");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        counterRoller = hardwareMap.get(DcMotorEx.class, "counterRoller");

        integration = hardwareMap.dcMotor.get("Integration");
        leftCR = hardwareMap.get(CRServo.class, "leftCR");
        rightCR = hardwareMap.get(CRServo.class, "rightCR");

        leftDolphin = hardwareMap.get(Servo.class, "leftDolphin");
        rightDolphin = hardwareMap.get(Servo.class, "rightDolphin");

        counterRoller.setVelocityPIDFCoefficients(3, 0, 0, 14.78);
        counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setVelocityPIDFCoefficients(250, 0, 1, 14.1);

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightRear.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        leftDolphin.setDirection(Servo.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{leftFront, leftRear, rightFront, rightRear}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-7.25, -6.0, DistanceUnit.INCH);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setHeading(0, AngleUnit.DEGREES);
        pinpoint.setPosition(home);

        ElapsedTime calibTimer = new ElapsedTime();
        while (!isStopRequested() && calibTimer.seconds() < 1.0) {
            pinpoint.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
            sleep(20);
        }

        headingZeroDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        headingTrimDeg = 0;

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(1);
        limelight.start();

        runtime.reset();
    }

    public void lowerDolphin() {
        leftDolphin.setPosition(0.95);
        rightDolphin.setPosition(0.7);
        is_lowered = true;
    }

    public void liftDolphin() {
        leftDolphin.setPosition(0.58);
        rightDolphin.setPosition(0.05);
        is_lowered = false;
    }

    private void handleAutoAimAndShoot() {
        switch (shootState) {
            case IDLE:
                if (pinpoint.getPosition() != null) {
                    lastTurnError = getHeadingError(calculateHeading());
                    aimTimer.reset();
                    settleTimer.reset();
                    shootState = ShootState.AIMING;
                } else {
                    setDrivePower(0, 0, 0, 0);
                    shootState = ShootState.SHOOTING;
                }
                break;

            case AIMING:
                double error = getHeadingError(calculateHeading());
                double derivative = error - lastTurnError;
                lastTurnError = error;

                if (Math.abs(error) <= AIM_TOLERANCE_DEG) {
                    setDrivePower(0, 0, 0, 0);
                    if (settleTimer.milliseconds() > 80) {
                        shootState = ShootState.SHOOTING;
                    }
                } else {
                    settleTimer.reset();
                    double power = (error * TURN_KP) + (derivative * TURN_KD);

                    if (power > 0) {
                        power = Math.min(Math.max(power, MIN_TURN_POWER), MAX_TURN_POWER);
                    } else {
                        power = Math.max(Math.min(power, -MIN_TURN_POWER), -MAX_TURN_POWER);
                    }

                    setDrivePower(-power, -power, power, power);
                }

                if (aimTimer.seconds() > 1.2) {
                    setDrivePower(0, 0, 0, 0);
                    shootState = ShootState.SHOOTING;
                }
                break;

            case SHOOTING:
                setDrivePower(0, 0, 0, 0);
                leftCR.setPower(-1);
                rightCR.setPower(1);
                integration.setPower(-1);
                break;
        }
    }

    private double getHeadingError(double targetDeg) {
        return normalizeAngle(targetDeg - getHeading());
    }

    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private double getHeading() {
        double rawDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        return normalizeAngle((rawDeg - headingZeroDeg) + headingTrimDeg);
    }

    private double getRawHeading() {
        return normalizeAngle(pinpoint.getHeading(AngleUnit.DEGREES));
    }

    private void setDrivePower(double lfPower, double lrPower, double rfPower, double rrPower) {
        leftFront.setPower(lfPower);
        leftRear.setPower(lrPower);
        rightFront.setPower(rfPower);
        rightRear.setPower(rrPower);
    }

    public void resetHeading() {
        pinpoint.update();
        headingZeroDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        headingTrimDeg = 0;
    }

    public double calculateHeading() {
        double x_offset = 0, y_offset = 0;

        if (pinpoint.getPosition().getY(DistanceUnit.INCH) < 72) {
            x_offset = hive1.getX(DistanceUnit.INCH) - pinpoint.getPosX(DistanceUnit.INCH);
            y_offset = hive1.getY(DistanceUnit.INCH) - pinpoint.getPosY(DistanceUnit.INCH);
        } else {
            x_offset = hive2.getX(DistanceUnit.INCH) - pinpoint.getPosX(DistanceUnit.INCH);
            y_offset = hive2.getY(DistanceUnit.INCH) - pinpoint.getPosY(DistanceUnit.INCH);
        }

        return Math.toDegrees(Math.atan2(y_offset, x_offset));
    }

    public double calculateDistance() {
        double x_offset = 0, y_offset = 0;

        if (pinpoint.getPosition().getY(DistanceUnit.INCH) < 72) {
            x_offset = hive1.getX(DistanceUnit.INCH) - pinpoint.getPosX(DistanceUnit.INCH);
            y_offset = hive1.getY(DistanceUnit.INCH) - pinpoint.getPosY(DistanceUnit.INCH);
        } else {
            x_offset = hive2.getX(DistanceUnit.INCH) - pinpoint.getPosX(DistanceUnit.INCH);
            y_offset = hive2.getY(DistanceUnit.INCH) - pinpoint.getPosY(DistanceUnit.INCH);
        }

        return Math.sqrt(x_offset * x_offset + y_offset * y_offset);
    }
}