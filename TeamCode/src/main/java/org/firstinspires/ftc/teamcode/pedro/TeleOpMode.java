package org.firstinspires.ftc.teamcode.pedro;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOpMode")
public class TeleOpMode extends OpMode {
    private Follower follower;
    private DcMotorEx flywheel, intake, transfer;
    private Servo led;
    //private Servo gate;

    double flywheelSpeed = 1150.0;
    boolean flywheelOn = false;
    boolean flywheelSpeedReached = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        led = hardwareMap.get(Servo.class, "led");
        //gate = hardwareMap.get(Servo.class, "gate");

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);

        double p = 130.0;
        double i = 0.0;
        double d = 0.0;
        double f = 21.5;

        flywheel.setVelocityPIDFCoefficients(p, i, d, f);
    }

    @Override
    public void start() {
        led.setPosition(0.280);
    }

    @Override
    public void stop() {
        led.setPosition(0.0);
    }

    @Override
    public void loop() {
        DrivePowers powers;

        if (OpModeStorage.team.equalsIgnoreCase("RED")) {
            if (OpModeStorage.role.equals("SHOOTER")) {
                powers = ManualDrive.fieldCentric(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            } else {
                powers = ManualDrive.fieldCentric(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            }
        } else {
            if (OpModeStorage.role.equals("SHOOTER")) {
                powers = ManualDrive.fieldCentric(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            } else {
                powers = ManualDrive.fieldCentric(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            }
        }

        ManualDrive.driveOrHold(follower, powers);

        // Intake
        if (intake.getDirection() != DcMotorSimple.Direction.REVERSE) {
            if (gamepad1.leftTriggerWasPressed()) {
                intake.setPower(1.0);
            }

            if (gamepad1.leftTriggerWasReleased()) {
                intake.setPower(0.0);
            }
        }

        // Outtake (takes precedent over the intake)
        if (transfer.getPower() == 0) {
            if (gamepad1.leftBumperWasPressed()) {
                intake.setDirection(DcMotorSimple.Direction.REVERSE);
                intake.setPower(1.0);
            }

            if (gamepad1.leftBumperWasReleased()) {
                intake.setDirection(DcMotorSimple.Direction.FORWARD);
                intake.setPower(0.0);
            }
        }

        // Flywheel
        if (gamepad1.yWasPressed()) {
            if (flywheelOn) {
                flywheelOn = false;
                flywheel.setVelocity(0.0);
            } else {
                flywheelOn = true;
                flywheel.setVelocity(flywheelSpeed);
            }
        }

        // Shooter
        if (gamepad1.rightTriggerWasPressed() && flywheel.getVelocity() >= 200 && flywheelOn) {
            //gate.setPosition(1.0);
            transfer.setPower(1.0);
            intake.setPower(1.0);
            intake.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        if (gamepad1.rightTriggerWasReleased()) {
            //gate.setPosition(0.0);
            transfer.setPower(0.0);
            intake.setPower(0.0);
        }

        if (flywheel.getVelocity() >= flywheelSpeed - 100 && flywheel.getVelocity() <= flywheelSpeed - 50) {
            gamepad1.rumble(1000);
        }

        if (flywheel.getVelocity() >= flywheelSpeed - 100) {
            led.setPosition(0.500);
        }

        if (flywheel.getVelocity() < flywheelSpeed - 100) {
            led.setPosition(0.280);
        }

        // Telemetry
        telemetry.addLine("====GENERAL====");
        telemetry.addLine("Current Position: (x, y, heading) (" +
                Math.round(follower.pose().x()) + ", " +
                Math.round(follower.pose().y()) + ", " +
                Math.round(Math.toDegrees(follower.pose().heading())) + "°)");

        telemetry.addLine();
        telemetry.addLine("====SHOOTER & INTAKE====");
        telemetry.addLine("Flywheel Targeted Velocity: " + flywheelSpeed);
        telemetry.addLine("Flywheel Velocity: " + Math.round(flywheel.getVelocity()));

        telemetry.update();
        follower.update();
    }
}