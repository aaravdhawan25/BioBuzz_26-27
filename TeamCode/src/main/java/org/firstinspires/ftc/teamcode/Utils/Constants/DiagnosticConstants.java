package org.firstinspires.ftc.teamcode.Utils.Constants;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Blocker;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Turret;

@Config
public class DiagnosticConstants {

    public static String color = "RED";
    public static Shooter.ShooterStates shooterState = Shooter.ShooterStates.TESTING;
    public static Intake.IntakeStates intakeState = Intake.IntakeStates.TESTING;
    public static Turret.TurretState turretState = Turret.TurretState.TESTING;
    public static Blocker.BlockerState blockerState = Blocker.BlockerState.CLOSED;
    public static double shooterTestingRPM = 1000;
    public static boolean isIntake = false;
    public static boolean isTransfer = false;
    public static boolean turretAuto = false;
    public static double turretManualPos = 0.5;

}
