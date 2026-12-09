package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.*;

import android.annotation.SuppressLint;

@Autonomous
public class AutoMode extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private DcMotorEx flywheel, intake, transfer;
    private Servo gate;
    double flywheelSpeed = 1120.0;

    // Pass-over info
    String team = "...";
    String role = "...";

    // RED POSES
    // Shooter role
    private final Pose redShootPose = poseFactory.of(64, 8, 90);
    private final Pose redGardenPose = poseFactory.of(28, 8, 180);
    private final Pose redGardenPose2 = poseFactory.of(11, 8, 180);
    private final Pose redCheckpoint = poseFactory.of(30, 96, 270);
    private final Pose redCheckpoint2 = poseFactory.of(24, 72, 270);
    private final Pose redShootPose2 = poseFactory.of(56, 128, 270);
    private final Pose redParkPose = poseFactory.of(16, 90, 270);

    // Passive
    private final Pose redPassivePose = poseFactory.of(36, 124, 270);
    private final Pose redPassiveParkPose = poseFactory.of(16, 120, 270);

    // BLUE POSES
    // Shooter
    private final Pose blueShootPose = poseFactory.of(80, 136, 270);
    private final Pose blueGardenPose = poseFactory.of(116, 136, 0);
    private final Pose blueGardenPose2 = poseFactory.of(133, 136, 0);
    private final Pose blueCheckpoint = poseFactory.of(114, 48, 90);
    private final Pose blueCheckpoint2 = poseFactory.of(120, 72, 90);
    private final Pose blueShootPose2 = poseFactory.of(88, 10, 90);
    private final Pose blueParkPose = poseFactory.of(128, 48, 90);

    // Secondary
    private final Pose blueSecondaryPose = poseFactory.of(80, 8, 90);

    // Passive
    private final Pose bluePassivePose = poseFactory.of(108, 8, 90);
    private final Pose bluePassiveParkPose = poseFactory.of(132, 24, 90);

    // PATHS
    // Shooter
    private Path shootToGarden;
    private Path gardenIntake;
    private Path gardenToCheckpoint;
    private Path checkpointToShoot;
    private Path shootToCheckpoint;
    private Path checkpointToCheckpoint2;
    private Path checkpoint2ToPark;

    // Secondary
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
                    flywheelSpeed = flywheelSpeed - 50;
                })
                .setDone(() -> true);

        return sequential(
                startFeed,
                follow(follower, gardenIntake),
                waitMs(2000),
                stopFeed
        );
    }

    private Command shoot() {
        Command startFlywheel = Command.build()
                .setStart(() -> flywheel.setVelocity(flywheelSpeed))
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
                waitMs(3000),
                startFeed,
                waitMs(2000),
                stopFeed
        );
    }

    private Command autoRoutine() {
        if (role.equals("SHOOTER")) {
            return sequential(
                    shoot(),
                    follow(follower, shootToGarden),
                    intakeGarden(),
                    follow(follower, gardenToCheckpoint),
                    follow(follower, checkpointToShoot),
                    shoot(),
                    follow(follower, shootToCheckpoint),
                    follow(follower, checkpointToCheckpoint2),
                    follow(follower, checkpoint2ToPark)
            );
        } else if (role.equals("SECONDARY")) {
            return sequential(
                    follow(follower, secondaryToShoot2),
                    //waitMs(10000),
                    shoot(),
                    follow(follower, shoot2ToPark)
            );
        } else {
            return sequential(
                    follow(follower, passiveToPark)
            );
        }
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        gate = hardwareMap.get(Servo.class, "gate");

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        gate.setPosition(0.8);

        double p = 200.0;
        double i = 0.0;
        double d = 0.0;
        double f = 17.3;

        flywheel.setVelocityPIDFCoefficients(p, i, d, f);

        follower.update();
    }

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

    @Override
    public void start() {
        if (team.equals("...")|| role.equals("...")) {
            throw new IllegalStateException("YOU NEED TO SELECT A TEAM AND A POSITION!");
        }

        OpModeStorage.team = team;
        OpModeStorage.role = role;

        if (team.equals("RED")) {
            if (role.equals("SHOOTER")) {
                follower.setPose(redShootPose);
            } else if (role.equals("SECONDARY")) {
                flywheelSpeed = flywheelSpeed - 50;
                follower.setPose(redShootPose2);
            } else {
                follower.setPose(redPassivePose);
            }
        } else {
            if (role.equals("SHOOTER")) {
                follower.setPose(blueShootPose);
            } else if (role.equals("SECONDARY")) {
                flywheelSpeed = flywheelSpeed - 50;
                follower.setPose(blueSecondaryPose);
            } else {
                follower.setPose(bluePassivePose);
            }
        }

        follower.update();

        if (team.equals("RED")) {
            shootToGarden = Paths.line(redShootPose, redGardenPose).linear(redShootPose, redGardenPose);
            gardenIntake = Paths.line(redGardenPose, redGardenPose2).linear(redGardenPose, redGardenPose2)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.1));
            gardenToCheckpoint = Paths.line(redGardenPose2, redCheckpoint).linear(redGardenPose2, redCheckpoint);
            checkpointToShoot = Paths.line(redCheckpoint, redShootPose2).linear(redCheckpoint, redShootPose2);
            shootToCheckpoint = Paths.line(redShootPose2, redCheckpoint).linear(redShootPose2, redCheckpoint);
            checkpointToCheckpoint2 = Paths.line(redCheckpoint, redCheckpoint2).linear(redCheckpoint, redCheckpoint2);
            checkpoint2ToPark = Paths.line(redCheckpoint2, redParkPose).linear(redCheckpoint2, redParkPose);
            passiveToPark = Paths.line(redPassivePose, redPassiveParkPose).linear(redPassivePose, redPassiveParkPose);
        } else {
            secondaryToShoot2 = Paths.line(blueSecondaryPose, blueShootPose2).linear(blueSecondaryPose, blueShootPose2);
            shoot2ToPark = Paths.line(blueShootPose2, bluePassiveParkPose).linear(blueShootPose2, bluePassiveParkPose);
            shootToGarden = Paths.line(blueShootPose, blueGardenPose).linear(blueShootPose, blueGardenPose);
            gardenIntake = Paths.line(blueGardenPose, blueGardenPose2).linear(blueGardenPose, blueGardenPose2)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.1));
            gardenToCheckpoint = Paths.line(blueGardenPose2, blueCheckpoint).linear(blueGardenPose2, blueCheckpoint);
            checkpointToShoot = Paths.line(blueCheckpoint, blueShootPose2).linear(blueCheckpoint, blueShootPose2);
            shootToCheckpoint = Paths.line(blueShootPose2, blueCheckpoint).linear(blueShootPose2, blueCheckpoint);
            checkpointToCheckpoint2 = Paths.line(blueCheckpoint, blueCheckpoint2).linear(blueCheckpoint, blueCheckpoint2);
            checkpoint2ToPark = Paths.line(blueCheckpoint2, blueParkPose).linear(blueCheckpoint2, blueParkPose);
            passiveToPark = Paths.line(bluePassivePose, bluePassiveParkPose).linear(bluePassivePose, bluePassiveParkPose);
        }

        schedule(autoRoutine());
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        // Telemetry
        telemetry.addLine("====GENERAL====");
        telemetry.addLine("Current Position: (x, y, heading) (" +
                Math.round(follower.pose().x()) + ", " +
                Math.round(follower.pose().y()) + ", " +
                Math.round(Math.toDegrees(follower.pose().heading())) + "°)");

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