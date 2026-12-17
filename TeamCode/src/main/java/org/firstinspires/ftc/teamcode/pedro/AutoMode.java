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
import static com.pedropathing.ivy.commands.Commands.*;

import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import android.annotation.SuppressLint;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class AutoMode extends OpMode {
    private static final double TARGET_SPEED_TOLERANCE = 20.0;
    private static final double SHOOTPOS2_SUBTRACTION = 25.0;
    private static final double CYCLE_TIME_MS = 1000.0;
    private static final double FLYWHEEL_TIMEOUT_MS = 4000.0;

    private static final double SHAKE_AMOUNT = 0.01;
    private static final double SHAKE_PERIOD_MS = 20; // time per up/down flip
    private static final double FLOWER_INTAKE_MS = 2000.0;
    private static final double FLOWER_TIMEOUT_MS = 4000.0;

    private static final double GARDEN_INTAKE_MS = 1000.0;
    private static final double GARDEN_TIMEOUT_MS = 7000.0;

    private static final double PATH_TIMEOUT_MS = 4000.0; // default path timeout

    private static final double WIGGLE_AMOUNT_IN = 0.5;    // distance each way, in inches
    private static final double WIGGLE_PERIOD_MS = 250.0;    // time per back/forth flip

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private DcMotorEx flywheel, intake, transfer;
    private Servo gate, flower;

    private static double secondaryWaitMs = 10000.0;

    // Pass-over info
    String team = "...";
    String role = "...";

    // RED POSES (blue is derived automatically via side())
    // Shooter role
    private final Pose redShootPose = poseFactory.of(64, 8, 90);
    private final Pose redGardenPose = poseFactory.of(29, 8, 180);
    private final Pose redGardenPose2 = poseFactory.of(13, 8, 180);
    private final Pose redCheckpoint = poseFactory.of(35, 96, 270);
    private final Pose redCheckpoint2 = poseFactory.of(24, 80, 270);
    private final Pose redShootPose2 = poseFactory.of(60, 128, 270);
    private final Pose redParkPose = poseFactory.of(16, 90, 270);
    private final Pose redFlowerPose = poseFactory.of(54, 120, 90);
    private final Pose redFlowerPose2 = poseFactory.of(54, 126, 90);
    private final Pose redFlowerBackPose = poseFactory.of(51, 114, 90);
    private final Pose red2FlowerPose = poseFactory.of(22, 43, 180);
    private final Pose red2FlowerPose2 = poseFactory.of(17, 43, 180);
    private final Pose red2FlowerExitPose = poseFactory.of(40, 112, 270);
    private Path wiggleOut, wiggleBack;           // flower 1
    private Path wiggle2Out, wiggle2Back;         // flower 2
    private Path startToFlower2, preFlower2ToFlower2, flower2ToExit, exitToShoot2;

    // Secondary
    private final Pose redSecondaryPose = poseFactory.of(64, 136, 270);
    private final Pose redSecondaryForward = poseFactory.of(64, 120, 270);

    // Passive
    private final Pose redPassivePose = poseFactory.of(36, 136, 270);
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
    private Path forwardToShoot2;
    private Path shootToCheckpoint;
    private Path checkpointToCheckpoint2;
    private Path checkpoint2ToPark;

    // Secondary
    private Path secondaryForward;
    private Path shoot2ToPark;

    // Passive
    private Path passiveToPark;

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

    private Command setGate(double position) {
        return Command.build()
                .setStart(() -> gate.setPosition(position))
                .setDone(() -> true);
    }

    private Command setFlywheel(double velocity) {
        return Command.build()
                .setStart(() -> flywheel.setVelocity(velocity))
                .setDone(() -> true);
    }

    private Command stopFlywheel() {
        return Command.build()
                .setStart(() -> flywheel.setPower(0.0))
                .setDone(() -> true);
    }

    private Command intakeGarden() {
        return sequential(
                setFeed(1.0),
                go(gardenIntake, GARDEN_TIMEOUT_MS),
                waitMs(GARDEN_INTAKE_MS),
                setFeed(0.0),
                setFlywheel(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION)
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

    private Command wiggleDrive(Path out, Path back, double durationMs) {
        int flips = (int) (durationMs / WIGGLE_PERIOD_MS);
        Command[] steps = new Command[flips];
        for (int i = 0; i < flips; i++) {
            steps[i] = go(i % 2 == 0 ? out : back, WIGGLE_PERIOD_MS);
        }
        return sequential(steps);
    }

    private Command intakeFlower() {
        return sequential(
                setFlower(Configuration.flowerDownPosition),
                waitMs(300),
                setFeed(1.0),
                go(shootToFlower, FLOWER_TIMEOUT_MS),
                go(preFlowerToFlower, PATH_TIMEOUT_MS),
                parallel(
                        wiggleDrive(wiggleOut, wiggleBack, FLOWER_INTAKE_MS),
                        shakeFlower()
                ),
                setFlywheel(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION)
        );
    }

    private Command intakeFlower2() {
        return sequential(
                setFlower(Configuration.flowerDownPosition),
                waitMs(300),
                setFeed(1.0),
                go(startToFlower2, FLOWER_TIMEOUT_MS),
                go(preFlower2ToFlower2, PATH_TIMEOUT_MS),
                parallel(
                        wiggleDrive(wiggle2Out, wiggle2Back, FLOWER_INTAKE_MS),
                        shakeFlower()
                ),
                setFlywheel(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION)
        );
    }

    private Command go(Path path, double timeoutMs) {
        return race(follow(follower, path), waitMs(timeoutMs));
    }

    private Command shoot(double target) {
        return sequential(
                setFlywheel(target),
                setFlower(Configuration.flowerUpPosition),
                waitForFlywheel(target),
                setGate(Configuration.gateOpenPosition),
                setFeed(1.0),
                waitMs(CYCLE_TIME_MS),
                setFeed(0.0),
                stopFlywheel(),
                setGate(Configuration.gateClosedPosition)
        );
    }

    private Command autoRoutine() {
        if (role.equals("SHOOTER")) {
            return sequential(
                    shoot(Configuration.baseFlywheelSpeed),

                    // --- GARDEN (disabled for now) ---
                    // go(shootToGarden, PATH_TIMEOUT_MS),
                    // intakeGarden(),
                    // go(gardenToCheckpoint, PATH_TIMEOUT_MS),
                    // go(checkpointToShoot, PATH_TIMEOUT_MS),
                    // shoot(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION),

                    // --- FLOWER 2 ---
                    intakeFlower2(),
                    go(flower2ToExit, PATH_TIMEOUT_MS),
                    go(exitToShoot2, PATH_TIMEOUT_MS),
                    shoot(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION),

                    // --- ORIGINAL FLOWER ---
                    intakeFlower(),
                    go(flowerBackOut, PATH_TIMEOUT_MS),
                    go(flowerToPreShoot, PATH_TIMEOUT_MS),
                    go(forwardToShoot2, PATH_TIMEOUT_MS),
                    shoot(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION),

                    // --- PARK ---
                    go(shootToCheckpoint, PATH_TIMEOUT_MS),
                    go(checkpointToCheckpoint2, PATH_TIMEOUT_MS),
                    go(checkpoint2ToPark, PATH_TIMEOUT_MS)
            );
        } else if (role.equals("SECONDARY")) {
            return sequential(
                    go(secondaryForward, PATH_TIMEOUT_MS),
                    go(forwardToShoot2, PATH_TIMEOUT_MS),
                    waitMs(secondaryWaitMs),
                    shoot(Configuration.baseFlywheelSpeed - SHOOTPOS2_SUBTRACTION),
                    go(shoot2ToPark, PATH_TIMEOUT_MS)
            );
        } else {
            return sequential(
                    go(passiveToPark, PATH_TIMEOUT_MS)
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

        battery = hardwareMap.voltageSensor.iterator().next();
        filteredVoltage = battery.getVoltage();
        applyFlywheelPIDF(filteredVoltage);

        gate.setPosition(Configuration.gateClosedPosition);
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

        if (role.equals("SECONDARY")) {
            telemetry.addLine();
            telemetry.addLine("====ADDITIONAL SETTINGS====");
            telemetry.addLine("Wait time: " + (secondaryWaitMs / 1000) + " seconds");
            telemetry.addLine("Left Trigger - Decrease by 1 second");
            telemetry.addLine("Right Trigger - Increase by 1 second");

            if (gamepad1.rightTriggerWasReleased()) {
                secondaryWaitMs += 1000.0;
            }

            if (gamepad1.leftTriggerWasPressed()) {
               if (secondaryWaitMs != 0.0) {
                   secondaryWaitMs -= 1000.0;
               }
            }
        }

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

    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private Path line(Pose from, Pose to, double maxSpeed) {
        return line(from, to).with(Constants.foresightConfig.maxPathSpeed.at(maxSpeed));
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
        shootToGarden           = line(shoot, garden);
        gardenIntake            = line(garden, garden2, 0.105);
        gardenToCheckpoint      = line(garden2, checkpoint);
        checkpointToShoot       = line(checkpoint, shoot2);
        shootToFlower           = line(shoot2, flowerPos);
        preFlowerToFlower       = line(flowerPos, flowerPos2, 0.7);
        flowerBackOut           = line(flowerPos2, flowerBack);
        flowerToPreShoot        = line(flowerPos2, forward);
        forwardToShoot2         = line(forward, shoot2);
        shootToCheckpoint       = line(shoot2, checkpoint);
        checkpointToCheckpoint2 = line(checkpoint, checkpoint2);
        checkpoint2ToPark       = line(checkpoint2, park);

        secondaryForward        = line(secondary, forward);
        shoot2ToPark            = line(shoot2, passivePark);

        passiveToPark           = line(passive, passivePark);

        double h = flowerPos2.heading(); // radians
        Pose wiggleB = poseFactory.of(
                flowerPos2.x() + WIGGLE_AMOUNT_IN * Math.cos(h),
                flowerPos2.y() + WIGGLE_AMOUNT_IN * Math.sin(h),
                Math.toDegrees(h));
        wiggleOut  = line(flowerPos2, wiggleB);
        wiggleBack = line(wiggleB, flowerPos2);

        Pose flower2Pos  = side(red2FlowerPose);
        Pose flower2Pos2 = side(red2FlowerPose2);
        Pose flower2Exit = side(red2FlowerExitPose);

        startToFlower2      = line(shoot, flower2Pos);
        preFlower2ToFlower2 = line(flower2Pos, flower2Pos2, 0.7);
        flower2ToExit       = line(flower2Pos2, flower2Exit);
        exitToShoot2        = line(flower2Exit, shoot2);

        double h2 = flower2Pos2.heading();
        Pose wiggle2B = poseFactory.of(
                flower2Pos2.x() + WIGGLE_AMOUNT_IN * Math.cos(h2),
                flower2Pos2.y() + WIGGLE_AMOUNT_IN * Math.sin(h2),
                Math.toDegrees(h2));
        wiggle2Out  = line(flower2Pos2, wiggle2B);
        wiggle2Back = line(wiggle2B, flower2Pos2);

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
        telemetry.addLine("Flywheel Targeted Velocity: " + Configuration.baseFlywheelSpeed);
        telemetry.addLine("Flywheel Velocity: " + String.format("%.1f", flywheel.getVelocity()));

        telemetry.addLine(team);
        telemetry.addLine(role);

        telemetry.update();
    }

    @Override
    public void stop() {
        flower.setPosition(Configuration.flowerUpPosition);

        OpModeStorage.autonomousEndPose = follower.pose();
    }
}