package org.firstinspires.ftc.teamcode.Utils.Constants;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;

@Config
public class ShooterConstants {

    public static double kP = 0;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 0;
    public static double idleRPM = 2000;
    public static double normRPM = 3000;
    public static double TICKS_PER_REV = 28;
    public static double MAX_RPM = 6000;
    public static double pollenPose = 0;
    public static double nectarPose = 0.5;
    public static double slidesPollenServoPOS = 0;
    public static double slidesNectarServoPOS = 0.5;
    public static Shooter.ShooterStates shooterState = Shooter.ShooterStates.OFF;


}
