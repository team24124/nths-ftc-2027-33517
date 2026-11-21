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

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.*;

@Autonomous
public class AutoMode extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private DcMotorEx flywheel, intake, transfer;
    double flywheelSpeed = 1150.0;

    // Pass-over info
    String team = "...";
    String role = "...";

    // Red Poses
    private final Pose redShootPose = poseFactory.of(60, 12, 90);
    private final Pose redPassivePose = poseFactory.of(36, 132, 270);
    private final Pose redParkPose = poseFactory.of(12, 90, 270);

    // Blue Poses
    private final Pose blueShootPose = poseFactory.of(84, 132, 270);
    private final Pose bluePassivePose = poseFactory.of(108, 12, 90);
    private final Pose blueParkPose = poseFactory.of(132, 18, 90);

    // Path methods
    private Path park(){
        if (team.equals("RED")) {
            if (role.equals("SHOOTER")) {
                return Paths.line(redShootPose, redParkPose).linear(redShootPose, redParkPose);
            } else {
                return Paths.line(redPassivePose, redParkPose).linear(redPassivePose, redParkPose);
            }
        } else {
            if (role.equals("SHOOTER")) {
                return Paths.line(blueShootPose, blueParkPose).linear(blueShootPose, blueParkPose);
            } else {
                return Paths.line(bluePassivePose, blueParkPose).linear(bluePassivePose, blueParkPose);
            }
        }
    }

    private Command shoot() {
        Command startFlywheel = Command.build()
                .setStart(() -> flywheel.setVelocity(flywheelSpeed))
                .setDone(() -> true);

        Command startFeed = Command.build()
                .setStart(() -> {
                    intake.setPower(1.0);
                    transfer.setPower(1.0);
                })
                .setDone(() -> true);

        Command stopFeed = Command.build()
                .setStart(() -> {
                    flywheel.setPower(0.0);
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                })
                .setDone(() -> true);

        return sequential(
                startFlywheel,
                waitMs(2000),
                startFeed,
                waitMs(2000),
                stopFeed
        );
    }

    private Command autoRoutine() {
        return sequential(
                shoot()
                //follow(follower, park())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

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

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);

        double p = 90.0;
        double i = 0.0;
        double d = 0.0;
        double f = 16.0;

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

        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}