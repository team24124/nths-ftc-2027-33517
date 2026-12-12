package org.firstinspires.ftc.teamcode.pedro;
import android.annotation.SuppressLint;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.lynx.LynxModule;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
public class TeleOp extends OpMode {
    private Follower follower;
    private DcMotorEx flywheel, intake, transfer;
    private Servo led, gate, flower;

    double flywheelSpeed = Configuration.baseFlywheelSpeed;
    boolean flywheelOn = false;
    boolean gateOpen = false;
    boolean flowerDown = false;
    boolean autoAlign = false;
    boolean autoAlignOverrideOff = true;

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

    // Per-goal aim points (field inches). Tune each independently.
    private static final double[][] RED_GOALS = {
            {58, 52},   // bottom: works well
            {60, 92}    // top: nudged +x (right) because it was aiming too far left
    };
    private static final double[][] BLUE_GOALS = {
            {86, 52},   // mirrored default, tune after testing
            {86, 92}
    };

    // ---- Shooter geometry / auto velocity (inches) ----
// Shooter offset from robot center, robot frame (+x forward, +y left)
    private static final double SHOOTER_OFFSET_X = -4.0; // 4 in behind center
    private static final double SHOOTER_OFFSET_Y = 4.0; // 4 in to the right of center

    private static final double GOAL_HEIGHT = 60.0;
    private static final double LAUNCH_HEIGHT = 11.0;
    private static final double LAUNCH_ANGLE = Math.toRadians(60.0); // above horizontal (30 deg from vertical)
    private static final double GRAVITY = 386.09;                    // in/s^2

    private static double[] shooterPosition(double x, double y, double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        return new double[]{
                x + SHOOTER_OFFSET_X * c - SHOOTER_OFFSET_Y * s,
                y + SHOOTER_OFFSET_X * s + SHOOTER_OFFSET_Y * c
        };
    }

    // Calibration: shooting from (64, 8, 90 deg) at 1100 works.
    private static final double[] REF_SHOOTER = shooterPosition(64, 8, Math.toRadians(90));
    private static final double REF_DISTANCE =
            Math.hypot(RED_GOALS[0][0] - REF_SHOOTER[0], RED_GOALS[0][1] - REF_SHOOTER[1]);
    private static final double REF_VELOCITY = Configuration.baseFlywheelSpeed;

    private static final double MIN_VELOCITY = 900.0;   // TUNE: safety clamps
    private static final double MAX_VELOCITY = 1400.0;
    private static final double VELOCITY_UPDATE_THRESHOLD = 10.0;

    // Exit speed (in/s) needed to hit GOAL_HEIGHT at horizontal distance d. NaN if unreachable.
    private static double exitSpeed(double d) {
        double c = Math.cos(LAUNCH_ANGLE);
        double denom = 2 * c * c * (d * Math.tan(LAUNCH_ANGLE) - (GOAL_HEIGHT - LAUNCH_HEIGHT));
        if (denom <= 0) return Double.NaN;
        return Math.sqrt(GRAVITY * d * d / denom);
    }

    private static final double REF_EXIT_SPEED = exitSpeed(REF_DISTANCE);

    private double goalDistance = 0;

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
        double[][] goals = red ? RED_GOALS : BLUE_GOALS;
        double[] best = null;
        double bestDist = Double.MAX_VALUE;

        for (double[] g : goals) {
            double d = Math.hypot(g[0] - x, g[1] - y);
            if (d < bestDist) {
                bestDist = d;
                best = g;
            }
        }
        return best;
    }

    private static double wrapAngle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a)); // wraps to (-pi, pi]
    }

    // Updates target heading + shooter-to-goal distance. Call once per loop while auto-align is on.
    private void updateAimTarget() {
        double x = follower.pose().x();
        double y = follower.pose().y();
        double heading = follower.pose().heading();

        double[] goal = nearestGoal(x, y);                    // goal choice uses robot center
        double[] shooter = shooterPosition(x, y, heading);

        double dx = goal[0] - shooter[0];
        double dy = goal[1] - shooter[1];
        targetHeading = Math.atan2(dy, dx) + SHOOTER_HEADING_OFFSET;
        goalDistance = Math.hypot(dx, dy);
    }

    private double alignTurnPower() {
        headingError = wrapAngle(targetHeading - follower.pose().heading());

        if (Math.abs(headingError) < ALIGN_DEADBAND) return 0.0;

        double turn = ALIGN_kP * headingError;
        return Math.max(-ALIGN_MAX_TURN, Math.min(ALIGN_MAX_TURN, turn));
    }

    private double velocityForDistance(double distance) {
        double s = exitSpeed(distance);
        if (Double.isNaN(s) || Double.isNaN(REF_EXIT_SPEED)) return MAX_VELOCITY;
        double v = REF_VELOCITY * (s / REF_EXIT_SPEED);   // scale from the calibrated shot
        return Math.max(MIN_VELOCITY, Math.min(MAX_VELOCITY, v));
    }

    // Single place to turn auto-align on/off so the flywheel speed always resets when it turns off
    private void setAutoAlign(boolean on) {
        if (on == autoAlign) return;
        autoAlign = on;
        if (!on) {
            setFlywheelTarget(Configuration.baseFlywheelSpeed);
        }
    }

    private void setFlywheelTarget(double v) {
        flywheelSpeed = v;
        if (flywheelOn) flywheel.setVelocity(v);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        /*for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }*/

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

        // Auto align override: cross completely disables auto-align regardless of the gate
        if (gamepad1.crossWasPressed()) {
            autoAlignOverrideOff = !autoAlignOverrideOff;
            // On: force off. Off again: resume following the gate state.
            setAutoAlign(!autoAlignOverrideOff && gateOpen);
        }

        if (autoAlign) {
            updateAimTarget();

            // Auto velocity (keeps running even while the driver overrides the turn)
            double v = velocityForDistance(goalDistance);
            if (Math.abs(v - flywheelSpeed) > VELOCITY_UPDATE_THRESHOLD) {
                setFlywheelTarget(v);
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

        // Gate (also drives auto-align: open = on, closed = off, unless overridden)
        if (gamepad1.squareWasPressed()) {
            gateOpen = !gateOpen;
            gate.setPosition(gateOpen ? Configuration.gateOpenPosition : Configuration.gateClosedPosition);
            if (!autoAlignOverrideOff) {
                setAutoAlign(gateOpen);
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
        telemetry.addLine("Auto Align Override: " + (autoAlignOverrideOff ? "ON (auto-align disabled)" : "OFF"));
        telemetry.addLine("Goal Distance: " + String.format("%.1f in", goalDistance));

        telemetry.update();
        follower.update();
    }
}