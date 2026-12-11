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
public class EXPERIMENTALTele extends OpMode {
    private Follower follower;
    private DcMotorEx flywheel, intake, transfer;
    private Servo led, gate, flower;

    double flywheelSpeed = Configuration.baseFlywheelSpeed;
    boolean flywheelOn = false;
    boolean gateOpen = false;
    boolean flowerDown = false;
    boolean autoAlign = false;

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

    // ---- Auto align ----
    private static final double FIELD_SIZE = 144.0;

    // Red goals (field inches). Top goal = same x, y flipped across the 144 field.
    private static final double[][] RED_GOALS = {
            {58, 52},
            {58, FIELD_SIZE - 52}   // (58, 92)
    };

    // Rotation added to the target angle so the SHOOTER faces the goal.
    // 0 = front of robot shoots; Math.PI = back; Math.PI/2 = left side; -Math.PI/2 = right side
    private static final double SHOOTER_HEADING_OFFSET = 0.0;

    private static final double ALIGN_kP = 1.2;                      // turn power per radian of error
    private static final double ALIGN_MAX_TURN = 0.8;
    private static final double ALIGN_DEADBAND = Math.toRadians(2);
    private static final double DRIVER_TURN_OVERRIDE = 0.1;          // right stick cancels auto turn

    private double targetHeading = 0, headingError = 0;

    private double[] nearestGoal(double x, double y) {
        boolean red = OpModeStorage.team.equalsIgnoreCase("RED");
        double[] best = null;
        double bestDist = Double.MAX_VALUE;

        for (double[] g : RED_GOALS) {
            double gx = red ? g[0] : FIELD_SIZE - g[0]; // mirror across x = 72 for blue
            double gy = g[1];
            double d = Math.hypot(gx - x, gy - y);
            if (d < bestDist) {
                bestDist = d;
                best = new double[]{gx, gy};
            }
        }
        return best;
    }

    private static double wrapAngle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a)); // wraps to (-pi, pi]
    }

    private double alignTurnPower() {
        double x = follower.pose().x();
        double y = follower.pose().y();
        double[] goal = nearestGoal(x, y);

        targetHeading = Math.atan2(goal[1] - y, goal[0] - x) + SHOOTER_HEADING_OFFSET;
        headingError = wrapAngle(targetHeading - follower.pose().heading());

        if (Math.abs(headingError) < ALIGN_DEADBAND) return 0.0;

        double turn = ALIGN_kP * headingError;
        return Math.max(-ALIGN_MAX_TURN, Math.min(ALIGN_MAX_TURN, turn));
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

        battery = hardwareMap.voltageSensor.iterator().next();
        filteredVoltage = battery.getVoltage();
        applyFlywheelPIDF(filteredVoltage);

        gate.setPosition(Configuration.gateClosedPosition);
    }

    @Override
    public void stop() {
        gate.setPosition(Configuration.gateOpenPosition);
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

        // Turn input: driver by default, auto-align when enabled (driver stick overrides)
        double turn = -gamepad1.right_stick_x;
        if (autoAlign && Math.abs(gamepad1.right_stick_x) < DRIVER_TURN_OVERRIDE) {
            turn = alignTurnPower();
        }

        if (OpModeStorage.team.equalsIgnoreCase("RED")) {
            powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    turn,
                    follower.pose().heading()
            );
        } else {
            powers = ManualDrive.fieldCentric(
                    gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    turn,
                    follower.pose().heading()
            );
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
        if (gamepad1.triangleWasPressed()) {
            flywheelOn = !flywheelOn;
            flywheel.setVelocity(flywheelOn ? flywheelSpeed : 0.0);
        }

        // Flower
        if (gamepad1.circleWasPressed()) {
            flowerDown = !flowerDown;
            flower.setPosition(flowerDown ? Configuration.flowerDownPosition : Configuration.flowerUpPosition);
        }

        // Gate
        if (gamepad1.squareWasPressed()) {
            gateOpen = !gateOpen;
            gate.setPosition(gateOpen ? Configuration.gateOpenPosition : Configuration.gateClosedPosition);
        }

        // Auto align toggle
        if (gamepad1.xWasPressed()) {
            autoAlign = !autoAlign;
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

        if (gateOpen) {
            if (flywheel.getVelocity() >= flywheelSpeed - 75) {
                led.setPosition(0.5);
            } else {
                led.setPosition(0.611);
            }
        } else {
            led.setPosition(0.28);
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
        telemetry.addLine("Auto Align: " + (autoAlign ? "ON" : "OFF") +
                "  target " + Math.round(Math.toDegrees(targetHeading)) +
                "°  err " + Math.round(Math.toDegrees(headingError)) + "°");

        telemetry.update();
        follower.update();
    }
}