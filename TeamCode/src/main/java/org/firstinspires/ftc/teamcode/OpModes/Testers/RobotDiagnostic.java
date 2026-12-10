package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.Robot.Commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.Robot.Commands.TelemetryCommand;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;

@TeleOp(name = "Robot Diagnostic")
public class RobotDiagnostic extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        Robot robot = new Robot(hardwareMap, telemetry, DiagnosticConstants.color, true);

        CommandScheduler.getInstance().schedule(
                new TelemetryCommand("=====Testing=====", () -> ""),
                new RunCommand(() -> robot.shooter.setState(DiagnosticConstants.shooterState)),
                new RunCommand(() -> robot.turret.setState(DiagnosticConstants.turretState)),
                new RunCommand(() -> robot.intake.setState(DiagnosticConstants.intakeState)),
                new RunCommand(() -> robot.blocker.setState(DiagnosticConstants.blockerState))
        );
        

        if (isStopRequested()){
            robot.stop();
            return;
        }

        waitForStart();
        while (opModeIsActive()){
            robot.update();
        }

        robot.stop();

    }

}
