package org.firstinspires.ftc.teamcode.OpModes.Autonomous;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.Robot.Commands.BlockerCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TelemetryCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TransferCancelCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TransferCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TurretCommand;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Blocker;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoConstants;
import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoPoseData;
import org.firstinspires.ftc.teamcode.Utils.Constants.BotConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoOutline extends OpMode {

    Robot robot;
    String color;
    SequentialCommandGroup autonomous;

    private AutoPaths paths;

    public AutoOutline(String color){
        this.color = color;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, color, true);
        paths = new AutoPaths(color);
        CommandScheduler.getInstance().schedule(
                new TelemetryCommand("Initialized", () -> "True"),
                new BlockerCommand(robot, Blocker.BlockerState.CLOSED),
                new TurretCommand(robot, Turret.TurretState.FORWARD),
                new IntakeCommand(robot, Intake.RampStates.RETRACTED)
        );

        autonomous = new SequentialCommandGroup(
                TelemetryCommand.removeCommand("Initialized"),

                new TelemetryCommand("Shooting Preloads", () -> ""),
                shootFour(),
                TelemetryCommand.removeCommand("Shooting Preloads"),



                new TelemetryCommand("Intake From Garden", () -> ""),
                intake(paths.startToGarden()),
                new TurretCommand(robot, Turret.TurretState.FORWARD),
                TelemetryCommand.removeCommand("Intake From Garden"),

                new TelemetryCommand("Driving To Launch", () -> ""),
                new FollowPathCommand(robot.follower, paths.gardenToLaunch()),
                TelemetryCommand.removeCommand("Driving To Launch"),

                new TelemetryCommand("Shooting Garden", () -> ""),
                shootFour(),
                TelemetryCommand.removeCommand("Shooting Garden"),



                new TelemetryCommand("Intake From Alliance", () -> ""),
                new TurretCommand(robot, Turret.TurretState.FORWARD),
                intake(paths.launchToAlliance()),

                TelemetryCommand.removeCommand("Intake From Alliance"),


                new TelemetryCommand("Shooting Alliance", () -> ""),
                shootFour(),
                TelemetryCommand.removeCommand("Shooting Alliance"),

                new TelemetryCommand("Parking", () -> ""),
                new ParallelCommandGroup(
                        new TurretCommand(robot, Turret.TurretState.FORWARD),
                        new FollowPathCommand(robot.follower, paths.allianceToPark())
                )


        );
    }

    @Override
    public void init_loop() {
        Telem.update();
    }

    @Override
    public void start(){
        CommandScheduler.getInstance().schedule(
                autonomous
        );
    }

    @Override
    public void loop() {
        robot.update();
    }

    public SequentialCommandGroup shootFour(){
        return new SequentialCommandGroup(
                new TurretCommand(robot, Turret.TurretState.MATH_CAMERA),
                new ShooterCommand(robot, Shooter.ShooterStates.MATH),
                new TransferCommand(robot),
                new WaitCommand(AutoConstants.shootingWaitMS),
                new TransferCancelCommand(robot)

        );
    }

    public ParallelCommandGroup intake(Path path) {
        return new ParallelCommandGroup(
                new FollowPathCommand(robot.follower, path),
                new SequentialCommandGroup(
                        new WaitCommand(AutoConstants.intakeOnWaitMS),
                        new IntakeCommand(robot, Intake.IntakeStates.ON),
                        new WaitUntilCommand(() -> !robot.follower.isBusy()),
                        new WaitCommand(AutoConstants.intakeWaitMS),
                        new IntakeCommand(robot, Intake.IntakeStates.OFF)

                )
        );
    }


    public class AutoPaths {

        PoseFactory poseFactory = PoseFactory.degrees();

        Pose startPose;
        Pose gardenPose;
        Pose launchPose;
        Pose gardenToLaunchControl;
        Pose allianceDepartPose;
        Pose allianceIntakePose;
        Pose allianceIntakeControl;
        Pose parkPose;
        Pose parkControl;

        public AutoPaths(String color) {
            startPose = pose(AutoPoseData.startPose, color);
            gardenPose = pose(AutoPoseData.gardenPose, color);

            launchPose = pose(AutoPoseData.launchPose, color);
            gardenToLaunchControl = pose(AutoPoseData.gardenToLaunchControl, color);

            allianceDepartPose = pose(AutoPoseData.allianceDepartPose, color);
            allianceIntakePose = pose(AutoPoseData.allianceIntakePose, color);
            allianceIntakeControl = pose(AutoPoseData.allianceIntakeControl, color);

            parkPose = pose(AutoPoseData.parkPose, color);
            parkControl = pose(AutoPoseData.parkControl, color);

            robot.follower.setPose(startPose);
        }

        private Pose pose(Pose pose, String color) {
            return poseFactory.of(
                    AutoPoseData.mirrorX(pose.x(), color),
                    AutoPoseData.mirrorY(pose.y(), color),
                    AutoPoseData.mirrorHeading(Math.toDegrees(pose.heading()), color));
        }

        public Path startToGarden() {
            return Paths.line(startPose, gardenPose).linear(startPose, gardenPose).with(
                    Constants.foresightConfig.maxDecelerationConstraint.at(AutoConstants.intakeGardenDecelRate)
            );
        }

        public Path gardenToLaunch() {
            return Paths.curve(gardenPose, gardenToLaunchControl, launchPose).tangent();
        }

        public Path launchToAlliance() {
            return Paths.curve(allianceDepartPose, allianceIntakeControl, allianceIntakePose).linear(allianceDepartPose, allianceIntakePose);
        }

        public Path allianceToPark() {
            return Paths.curve(allianceIntakePose, parkControl, parkPose).reverseTangent();
        }
    }

}