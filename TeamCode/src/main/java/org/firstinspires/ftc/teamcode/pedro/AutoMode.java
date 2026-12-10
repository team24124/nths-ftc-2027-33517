package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.*;

import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import android.annotation.SuppressLint;

import static com.pedropathing.ivy.groups.Groups.parallel;

@Autonomous
public class AutoMode extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private DcMotorEx flywheel, intake, transfer;
    private Servo gate, flower;
    double flywheelSpeed = Configuration.baseFlywheelSpeed;

    private static final double TARGET_SPEED_TOLERANCE = 20.0;
    private static final double SHOOTPOS2_SUBTRACTION = 35.0;
    private static final double FLYWHEEL_TIMEOUT_MS = 4000; // gives up on waiting if it doesn't start shooting after this amount of time

    private static final double SHAKE_AMOUNT = 0.01;  // small wiggle size
    private static final double SHAKE_PERIOD_MS = 20; // time per up/down flip
    private static final double FLOWER_INTAKE_MS = 4000.0;

    // Pass-over info
    String team = "...";
    String role = "...";

    // RED POSES (blue is derived automatically via side())
    // Shooter role
    private final Pose redShootPose = poseFactory.of(64, 8, 90);
    private final Pose redGardenPose = poseFactory.of(28, 8, 180);
    private final Pose redGardenPose2 = poseFactory.of(11.5, 8, 180);
    private final Pose redCheckpoint = poseFactory.of(35, 96, 270);
    private final Pose redCheckpoint2 = poseFactory.of(24, 72, 270);
    private final Pose redShootPose2 = poseFactory.of(56, 128, 270);
    private final Pose redParkPose = poseFactory.of(16, 90, 270);
    private final Pose redFlowerPose = poseFactory.of(53, 120, 90);
    private final Pose redFlowerPose2 = poseFactory.of(53, 127.5, 90);
    private final Pose redFlowerBackPose = poseFactory.of(51, 110, 90);

    // Secondary
    private final Pose redSecondaryPose = poseFactory.of(64, 136, 270);
    private final Pose redSecondaryForward = poseFactory.of(64, 110, 270);

    // Passive
    private final Pose redPassivePose = poseFactory.of(36, 124, 270);
    private final Pose redPassiveParkPose = poseFactory.of(16, 120, 270);

    // PATHS
    // Shooter
    private Path shootToGarden;
    private Path gardenIntake;
    private Path gardenToCheckpoint;
    private Path checkpointToShoot;
    private Path shootToFlower;
    private Path preFlowerToFlower;
    private Path flowerBackOut;
    private Path flowerToPreShoot;
    private Path preShootToShoot;
    private Path shootToCheckpoint;
    private Path checkpointToCheckpoint2;
    private Path checkpoint2ToPark;

    // Secondary
    private Path secondaryForward;
    private Path secondaryToShoot2;
    private Path shoot2ToPark;

    // Passive
    private Path passiveToPark;

    private Command intakeGarden() {
        Command startFeed = Command.build()
                .setStart(() -> {
                    intake.setPower(1.0);
                    transfer.setPower(1.0);
                })
                .setDone(() -> true);

        Command stopFeed = Command.build()
                .setStart(() -> {
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                })
                .setDone(() -> true);

        Command startFlywheel = Command.build()
                .setStart(() -> flywheel.setVelocity(flywheelSpeed - SHOOTPOS2_SUBTRACTION))
                .setDone(() -> true);

        return sequential(
                startFeed,
                follow(follower, gardenIntake),
                waitMs(2000),
                stopFeed,
                startFlywheel
        );
    }

    private Command setFlower(double position) {
        return Command.build()
                .setStart(() -> flower.setPosition(position))
                .setDone(() -> true);
    }

    private Command setFeed(double power) {
        return Command.build()
                .setStart(() -> {
                    intake.setPower(power);
                    transfer.setPower(power);
                })
                .setDone(() -> true);
    }

    private Command shakeFlower() {
        final ElapsedTime total = new ElapsedTime();
        final ElapsedTime tick = new ElapsedTime();
        final boolean[] up = {false};
        return Command.build()
                .setStart(() -> { total.reset(); tick.reset(); })
                .setExecute(() -> {
                    if (tick.milliseconds() > SHAKE_PERIOD_MS) {
                        tick.reset();
                        up[0] = !up[0];
                        flower.setPosition(up[0] ? Configuration.flowerDownPosition + SHAKE_AMOUNT : Configuration.flowerDownPosition);
                    }
                })
                .setDone(() -> total.milliseconds() > FLOWER_INTAKE_MS);
    }

    private Command intakeFlower() {
        Command startFlywheel = Command.build()
                .setStart(() -> flywheel.setVelocity(flywheelSpeed - SHOOTPOS2_SUBTRACTION))
                .setDone(() -> true);

        return sequential(
                setFlower(Configuration.flowerDownPosition),
                waitMs(300),
                setFeed(1.0),
                follow(follower, shootToFlower),
                parallel(
                        follow(follower, preFlowerToFlower),
                        shakeFlower()
                ),
                startFlywheel
        );
    }

    private Command waitForFlywheel(double target) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setDone(() ->
                        Math.abs(flywheel.getVelocity() - target) <= TARGET_SPEED_TOLERANCE
                                || timer.milliseconds() > FLYWHEEL_TIMEOUT_MS);
    }

    private Command shoot(double shootSpeed) {
        final double target = shootSpeed == 0.0 ? flywheelSpeed : shootSpeed;

        Command startFlywheel = Command.build()
                .setStart(() -> {
                    flywheel.setVelocity(target);
                    flower.setPosition(Configuration.flowerUpPosition);
                })
                .setDone(() -> true);

        Command startFeed = Command.build()
                .setStart(() -> {
                    gate.setPosition(1.0);
                    intake.setPower(1.0);
                    transfer.setPower(1.0);
                })
                .setDone(() -> true);

        Command stopFeed = Command.build()
                .setStart(() -> {
                    flywheel.setPower(0.0);
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                    gate.setPosition(0.8);
                })
                .setDone(() -> true);

        return sequential(
                startFlywheel,
                waitForFlywheel(target),
                startFeed,
                waitMs(2000),
                stopFeed
        );
    }

    private Command autoRoutine() {
        if (role.equals("SHOOTER")) {
            return sequential(
                    shoot(0.0),
                    follow(follower, shootToGarden),
                    race(intakeGarden(), waitMs(10000)),
                    follow(follower, gardenToCheckpoint),
                    follow(follower, checkpointToShoot),
                    shoot(flywheelSpeed - SHOOTPOS2_SUBTRACTION),
                    race(intakeFlower(), waitMs(6000)),
                    follow(follower, flowerBackOut),
                    follow(follower, flowerToPreShoot),
                    follow(follower, preShootToShoot),
                    shoot(flywheelSpeed - SHOOTPOS2_SUBTRACTION),
                    follow(follower, shootToCheckpoint),
                    follow(follower, checkpointToCheckpoint2),
                    follow(follower, checkpoint2ToPark)
            );
        } else if (role.equals("SECONDARY")) {
            return sequential(
                    follow(follower, secondaryForward),
                    follow(follower, secondaryToShoot2),
                    waitMs(10000),
                    shoot(flywheelSpeed - SHOOTPOS2_SUBTRACTION),
                    follow(follower, shoot2ToPark)
            );
        } else {
            return sequential(
                    follow(follower, passiveToPark)
            );
        }
    }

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
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        //flywheel.setVelocityPIDFCoefficients(Configuration.p, Configuration.i, Configuration.d, Configuration.f);

        battery = hardwareMap.voltageSensor.iterator().next();
        filteredVoltage = battery.getVoltage();
        applyFlywheelPIDF(filteredVoltage);

        gate.setPosition(0.8);
        flower.setPosition(Configuration.flowerUpPosition);

        follower.update();
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void init_loop() {
        telemetry.addLine("====SETUP AUTO====");
        telemetry.addLine("TEAM CHOSEN: " + team);
        telemetry.addLine("Left Bumper - Red");
        telemetry.addLine("Right Bumper - Blue");
        telemetry.addLine();
        telemetry.addLine("ROLE CHOSEN: " + role);
        telemetry.addLine("△ - Shooter");
        telemetry.addLine("□ - Secondary Shooter");
        telemetry.addLine("✖ - Passive");

        double rest = battery.getVoltage();
        telemetry.addLine();
        telemetry.addLine("====BATTERY INFO====");
        telemetry.addLine(String.format("Battery (rest): %.2f V", rest));

        if (rest < Configuration.criticalVoltage) {
            telemetry.addLine("!! BATTERY CRITICAL - SWAP RECOMMENDED !!");
        } else if (rest < Configuration.warningVoltage) {
            telemetry.addLine("Battery low - consider swapping");
        } else {
            telemetry.addLine("Battery OK");
        }
        telemetry.update();

        if (gamepad1.leftBumperWasPressed()) {
            team = "RED";
        }

        if (gamepad1.rightBumperWasPressed()) {
            team = "BLUE";
        }

        if (gamepad1.yWasPressed()) {
            role = "SHOOTER";
        }

        if (gamepad1.squareWasPressed()) {
            role = "SECONDARY";
        }

        if (gamepad1.aWasPressed()) {
            role = "PASSIVE";
        }
    }

    // Pose flipping
    private static final double FIELD_SIZE = 144;

    private Pose flip(Pose p) {
        double headingDeg = Math.toDegrees(p.heading()) + 180;
        headingDeg = ((headingDeg % 360) + 360) % 360;
        return poseFactory.of(FIELD_SIZE - p.x(), FIELD_SIZE - p.y(), headingDeg);
    }

    private Pose side(Pose redPose) {
        return team.equals("RED") ? redPose : flip(redPose);
    }

    @Override
    public void start() {
        if (team.equals("...") || role.equals("...")) {
            throw new IllegalStateException("YOU NEED TO SELECT A TEAM AND A POSITION!");
        }

        OpModeStorage.team = team;
        OpModeStorage.role = role;

        // Assign every pose for the chosen team
        Pose shoot       = side(redShootPose);
        Pose garden      = side(redGardenPose);
        Pose garden2     = side(redGardenPose2);
        Pose flowerPos   = side(redFlowerPose);
        Pose flowerPos2  = side(redFlowerPose2);
        Pose flowerBack  = side(redFlowerBackPose);
        Pose checkpoint  = side(redCheckpoint);
        Pose checkpoint2 = side(redCheckpoint2);
        Pose shoot2      = side(redShootPose2);
        Pose park        = side(redParkPose);
        Pose secondary   = side(redSecondaryPose);
        Pose forward     = side(redSecondaryForward);
        Pose passive     = side(redPassivePose);
        Pose passivePark = side(redPassiveParkPose);

        // Starting pose
        if (role.equals("SHOOTER")) {
            follower.setPose(shoot);
        } else if (role.equals("SECONDARY")) {
            follower.setPose(secondary);
        } else {
            follower.setPose(passive);
        }

        follower.update();

        // Paths
        shootToGarden = Paths.line(shoot, garden).linear(shoot, garden);
        gardenIntake = Paths.line(garden, garden2).linear(garden, garden2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.11));
        gardenToCheckpoint = Paths.line(garden2, checkpoint).linear(garden2, checkpoint);
        checkpointToShoot = Paths.line(checkpoint, shoot2).linear(checkpoint, shoot2);
        shootToFlower     = Paths.line(shoot2, flowerPos).linear(shoot2, flowerPos);
        preFlowerToFlower = Paths.line(flowerPos, flowerPos2).linear(flowerPos, flowerPos2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
        flowerBackOut     = Paths.line(flowerPos2, flowerBack).linear(flowerPos2, flowerBack)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.2));
        flowerToPreShoot  = Paths.line(flowerPos2, forward).linear(flowerPos2, forward);
        preShootToShoot   = Paths.line(forward, shoot2).linear(forward, shoot2);
        shootToCheckpoint = Paths.line(shoot2, checkpoint).linear(shoot2, checkpoint);
        checkpointToCheckpoint2 = Paths.line(checkpoint, checkpoint2).linear(checkpoint, checkpoint2);
        checkpoint2ToPark = Paths.line(checkpoint2, park).linear(checkpoint2, park);

        secondaryForward = Paths.line(secondary, forward).linear(secondary, forward);
        secondaryToShoot2 = Paths.line(forward, shoot2).linear(forward, shoot2);
        shoot2ToPark = Paths.line(shoot2, passivePark).linear(shoot2, passivePark);

        passiveToPark = Paths.line(passive, passivePark).linear(passive, passivePark);

        schedule(autoRoutine());
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        if (voltageTimer.seconds() > 0.25) {
            voltageTimer.reset();
            filteredVoltage = 0.8 * filteredVoltage + 0.2 * battery.getVoltage();
            if (Math.abs(filteredVoltage - lastAppliedVoltage) > 0.1) {
                applyFlywheelPIDF(filteredVoltage);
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

        telemetry.addLine(team);
        telemetry.addLine(role);

        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}