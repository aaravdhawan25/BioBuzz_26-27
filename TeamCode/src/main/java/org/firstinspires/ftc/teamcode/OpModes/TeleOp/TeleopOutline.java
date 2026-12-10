package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Robot.Commands.BlockerCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TransferCancelCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TransferCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TurretCommand;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Blocker;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Turret;

public class TeleopOutline extends LinearOpMode {

    private final String color;

    public TeleopOutline(String color) {
        this.color = color;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(hardwareMap, telemetry, color, false);
        GamepadEx gp1 = new GamepadEx(gamepad1);
        GamepadEx gp2 = new GamepadEx(gamepad2);

        gp1.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(
                new TurretCommand(robot, Turret.TurretState.MATH)
        );
        gp1.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenReleased(
                new TurretCommand(robot, Turret.TurretState.FORWARD)
        );

        gp1.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(
                new InstantCommand(robot::resetPosition)
        );

        gp1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(
                new IntakeCommand(robot, Intake.IntakeStates.REVERSE)
        );
        gp1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenReleased(
                new IntakeCommand(robot, Intake.IntakeStates.OFF)
        );

        // ---------- Driver 2: intake, ramp, shooting ----------
        gp2.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(
                new IntakeCommand(robot, Intake.IntakeStates.ON)
        );
        gp2.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenReleased(
                new IntakeCommand(robot, Intake.IntakeStates.OFF)
        );

        gp2.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(
                new SequentialCommandGroup(
                        new IntakeCommand(robot, Intake.IntakeStates.ON),
                        new IntakeCommand(robot, Intake.RampStates.DEPLOYED)
                )
        );
        gp2.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenReleased(
                new SequentialCommandGroup(
                        new IntakeCommand(robot, Intake.IntakeStates.OFF),
                        new IntakeCommand(robot, Intake.RampStates.RETRACTED)
                )
        );

        gp2.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new ParallelCommandGroup(
                        new ShooterCommand(robot, Shooter.ShooterStates.NORMAL),
                        new TransferCommand(robot)
                )
        );
        gp2.getGamepadButton(GamepadKeys.Button.Y).whenReleased(
                new TransferCancelCommand(robot)
        );

        CommandScheduler.getInstance().schedule(
                new BlockerCommand(robot, Blocker.BlockerState.CLOSED),
                new TurretCommand(robot, Turret.TurretState.FORWARD),
                new IntakeCommand(robot, Intake.RampStates.RETRACTED)
        );

        waitForStart();

        if (isStopRequested()) {
            robot.stop();
            return;
        }

        while (opModeIsActive()) {
            ManualDrive.driveOrHold(
                    robot.follower,
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );
            robot.update();
        }

        robot.stop();
    }
}