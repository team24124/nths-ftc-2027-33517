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

@Autonomous
public class AutoMode extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private DcMotorEx flywheel, intake, transfer;
    private Servo gate;
    double flywheelSpeed = 1125.0;

    // Pass-over info
    String team = "...";
    String role = "...";

    // Red Poses
    private final Pose redShootPose = poseFactory.of(64, 8, 90);
    private final Pose redGardenPose = poseFactory.of(30, 8, 180);
    private final Pose redGardenPose2 = poseFactory.of(12, 8, 180);
    private final Pose redParkPose = poseFactory.of(16, 90, 90);
    private final Pose redPassivePose = poseFactory.of(36, 124, 270);
    private final Pose redPassiveParkPose = poseFactory.of(16, 108, 270);

    // Blue Poses
    private final Pose blueShootPose = poseFactory.of(80, 136, 270);
    private final Pose blueParkPose = poseFactory.of(124, 44, 270);
    private final Pose bluePassivePose = poseFactory.of(108, 8, 90);
    private final Pose bluePassiveParkPose = poseFactory.of(128, 24, 90);

    // Paths
    private Path shootToGarden;
    private Path gardenIntake;
    private Path passiveToPark;
    private Path gardenToShoot;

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

        if (role.equals("SHOOTER")) {
            return sequential(
                    startFeed,
                    follow(follower, gardenIntake),
                    waitMs(2000),
                    stopFeed
            );
        } else {
            return null;
        }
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

        if (role.equals("SHOOTER")) {
            return sequential(
                    startFlywheel,
                    waitMs(3000),
                    startFeed,
                    waitMs(2000),
                    stopFeed
            );
        } else {
            return follow(follower, passiveToPark);
        }
    }

    private Command autoRoutine() {
        return sequential(
                shoot(),
                follow(follower, shootToGarden),
                intakeGarden(),
                follow(follower,gardenToShoot),
                shoot()
        );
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

        double p = 130.0;
        double i = 0.0;
        double d = 0.0;
        double f = 17.0;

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
        telemetry.addLine("Triangle Button - Shooter");
        telemetry.addLine("X Button - Passive");

        if (gamepad1.leftBumperWasPressed()) {
            team = "RED";
        }

        if (gamepad1.rightBumperWasPressed()) {
            team = "BLUE";
        }

        if (gamepad1.yWasPressed()) {
            role = "SHOOTER";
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
            } else {
                follower.setPose(redPassivePose);
            }
        } else {
            if (role.equals("SHOOTER")) {
                follower.setPose(blueShootPose);
            } else {
                follower.setPose(bluePassivePose);
            }
        }

        follower.update();

        if (team.equals("RED")) {
            if (role.equals("SHOOTER")) {
                shootToGarden = Paths.line(redShootPose, redGardenPose).linear(redShootPose, redGardenPose);
                gardenIntake = Paths.line(redGardenPose, redGardenPose2).linear(redGardenPose, redGardenPose2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.15));
                gardenToShoot = Paths.line(redGardenPose2, redShootPose).linear(redGardenPose2, redShootPose);
            } else {
                passiveToPark = Paths.line(redPassivePose, redPassiveParkPose).linear(redPassivePose, redPassiveParkPose);
            }
        } else {
            if (role.equals("SHOOTER")) {
                shootToGarden = Paths.line(blueShootPose, blueParkPose).linear(blueShootPose, blueParkPose);
            } else {
                passiveToPark = Paths.line(bluePassivePose, bluePassiveParkPose).linear(bluePassivePose, bluePassiveParkPose);
            }
        }

        schedule(autoRoutine());
    }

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
        telemetry.addLine("Flywheel Velocity: " + Math.round(flywheel.getVelocity()));

        telemetry.addLine(team);
        telemetry.addLine(role);

        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}