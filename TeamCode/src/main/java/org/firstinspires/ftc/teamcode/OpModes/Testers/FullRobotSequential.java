package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Robot.Commands.BlockerCommand;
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
import org.firstinspires.ftc.teamcode.Utils.Telem;

@TeleOp(name = "Full Robot Sequential")
public class FullRobotSequential extends OpMode {

    SequentialCommandGroup diagnostic;
    Robot robot;
    long preloadStart;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);

        CommandScheduler.getInstance().schedule(
                new TelemetryCommand("Initialized", () -> "True"),
                new TelemetryCommand("WARNING", () -> "Stop if anything does not work as intended"),
                new BlockerCommand(robot, Blocker.BlockerState.CLOSED),
                new TurretCommand(robot, Turret.TurretState.FORWARD)
        );

        diagnostic = new SequentialCommandGroup(
                TelemetryCommand.removeCommand("Initialized"),

                new TelemetryCommand("Testing", () -> "Intake and Transfer"),
                new IntakeCommand(robot, Intake.IntakeStates.ON),
                new WaitCommand(3000),
                new IntakeCommand(robot, Intake.IntakeStates.REVERSE),
                new WaitCommand(3000),
                new IntakeCommand(robot, Intake.IntakeStates.OFF),
                TelemetryCommand.removeCommand("Testing"),

                new TelemetryCommand("Testing", () -> "Blocker and Slides"),
                new WaitCommand(1500),
                new BlockerCommand(robot, Blocker.BlockerState.OPEN),
                new WaitCommand(3000),
                new BlockerCommand(robot, Blocker.BlockerState.CLOSED),
                TelemetryCommand.removeCommand("Testing"),

                new TelemetryCommand("Testing", () -> "Turret"),
                new WaitCommand(1500),
                new TurretCommand(robot, Turret.TurretState.MATH),
                new WaitCommand(3000),
                new TurretCommand(robot, Turret.TurretState.FORWARD),
                TelemetryCommand.removeCommand("Testing"),

                new TelemetryCommand("Testing", () -> "Shooter and Auto Transfer"),
                new InstantCommand(() -> preloadStart = System.currentTimeMillis()),
                new TelemetryCommand("Preload balls", () -> {
                    long msLeft = Math.max(0, 10000 - (System.currentTimeMillis() - preloadStart));
                    return "starting in " + (msLeft + 999) / 1000 + " s";
                }),
                new WaitCommand(10000),
                TelemetryCommand.removeCommand("Preload balls"),
                new ParallelCommandGroup(
                        new ShooterCommand(robot, Shooter.ShooterStates.NORMAL),
                        new TransferCommand(robot)
                ),
                new WaitCommand(2000),
                new TransferCancelCommand(robot),
                TelemetryCommand.removeCommand("Testing"),

                new TelemetryCommand("Done", () -> "Full bot tested")
        );
    }

    @Override
    public void init_loop() {
        Telem.update();
    }

    @Override
    public void start() {
        CommandScheduler.getInstance().schedule(
                diagnostic)
        ;
    }

    @Override
    public void loop() {
        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}