package org.firstinspires.ftc.teamcode.pedro;
import android.annotation.SuppressLint;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.lynx.LynxModule;

@TeleOp
public class TeleOpMode extends OpMode {
    private Follower follower;
    private DcMotorEx flywheel, intake, transfer;
    private Servo led, gate, flower;

    double flywheelSpeed = Configuration.baseFlywheelSpeed;
    boolean flywheelOn = false;
    boolean gateOpen = false;
    boolean flowerDown = false;

    private VoltageSensor battery;
    private double filteredVoltage, lastAppliedVoltage;
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private void applyFlywheelPIDF(double volts) {
        double k = Configuration.nominalVoltage / volts;
        flywheel.setVelocityPIDFCoefficients(
                Configuration.p * k, Configuration.i * k,
                Configuration.d * k, Configuration.f * k);
        lastAppliedVoltage = volts;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        led = hardwareMap.get(Servo.class, "led");
        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");

        flywheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorEx.Direction.FORWARD);
        //flywheel.setVelocityPIDFCoefficients(Configuration.p, Configuration.i, Configuration.d, Configuration.f);

        battery = hardwareMap.voltageSensor.iterator().next();
        filteredVoltage = battery.getVoltage();
        applyFlywheelPIDF(filteredVoltage);

        gate.setPosition(0.8);
    }

    @Override
    public void start() {
        led.setPosition(0.280);
    }

    @Override
    public void stop() {
        gate.setPosition(1.0);
        led.setPosition(0.0);
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void init_loop() {
        double rest = battery.getVoltage();
        telemetry.addLine(String.format("Battery (rest): %.2f V", rest));

        if (rest < Configuration.criticalVoltage) {
            telemetry.addLine("!! BATTERY CRITICAL - SWAP RECOMMENDED !!");
        } else if (rest < Configuration.warningVoltage) {
            telemetry.addLine("Battery low - consider swapping");
        } else {
            telemetry.addLine("Battery OK");
        }
        telemetry.update();
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        DrivePowers powers;

        if (voltageTimer.seconds() > 0.25) {
            voltageTimer.reset();
            filteredVoltage = 0.8 * filteredVoltage + 0.2 * battery.getVoltage();
            if (Math.abs(filteredVoltage - lastAppliedVoltage) > 0.1) {
                applyFlywheelPIDF(filteredVoltage);
            }
        }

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
            powers = ManualDrive.fieldCentric(
                    gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading()
            );

            /*if (OpModeStorage.role.equals("SHOOTER")) {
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
            }*/
        }

        ManualDrive.driveOrHold(follower, powers);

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

        // Flower
        if (gamepad1.circleWasPressed()) {
            if (flowerDown) {
                flowerDown = false;
                flower.setPosition(Configuration.flowerUpPosition);
            } else {
                flowerDown = true;
                flower.setPosition(Configuration.flowerDownPosition);
            }
        }

        // Shooter
        if (gamepad1.rightTriggerWasPressed()) {
            transfer.setPower(1.0);
            intake.setPower(1.0);
            intake.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        if (gamepad1.rightTriggerWasReleased()) {
            transfer.setPower(0.0);
            intake.setPower(0.0);
        }

        if (flywheel.getVelocity() >= flywheelSpeed - 75 && flywheel.getVelocity() <= flywheelSpeed - 50 && gateOpen) {
            gamepad1.rumble(1000);
        }

        if (flywheel.getVelocity() >= flywheelSpeed - 75 && gateOpen) {
            led.setPosition(0.500);
        } else {
            led.setPosition(0.280);
        }

        if (gamepad1.squareWasPressed()) {
            if (gateOpen) {
                gateOpen = false;
                gate.setPosition(0.8);
            } else {
                gateOpen = true;
                gate.setPosition(1.0);
            }
        }

        // Telemetry
        telemetry.addLine("====GENERAL====");
        telemetry.addLine("Current Position: (x, y, heading) (" +
                Math.round(follower.pose().x()) + ", " +
                Math.round(follower.pose().y()) + ", " +
                Math.round(Math.toDegrees(follower.pose().heading())) + "°)");
        telemetry.addLine("Battery: " + String.format("%.2f V", filteredVoltage));

        telemetry.addLine();
        telemetry.addLine("====SHOOTER & INTAKE====");
        telemetry.addLine("Flywheel Targeted Velocity: " + flywheelSpeed);
        telemetry.addLine("Flywheel Velocity: " + String.format("%.1f", flywheel.getVelocity()));
        telemetry.addLine("Gate: " + (gateOpen ? "OPEN" : "CLOSED"));
        telemetry.addLine("Flower: " + (flowerDown ? "DOWN" : "UP"));

        telemetry.update();
        follower.update();
    }
}