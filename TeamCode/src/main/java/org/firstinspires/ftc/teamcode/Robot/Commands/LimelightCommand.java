package org.firstinspires.ftc.teamcode.Robot.Commands;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.LimelightCamera;

public class LimelightCommand extends ParallelCommandGroup {

    public LimelightCommand(Robot robot, LimelightCamera.LimelightState state){

        addCommands(
                new InstantCommand(() -> robot.limelight.setState(state), robot.limelight)
        );

    }

}
