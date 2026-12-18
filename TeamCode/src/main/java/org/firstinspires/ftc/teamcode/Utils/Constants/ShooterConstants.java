package org.firstinspires.ftc.teamcode.Utils.Constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {

    public static double maxCompensationRPM = 6000;
    public static double kP = 0.0005;
    public static double kFT = 1.0;
    public static double kF = kFT / maxCompensationRPM;

    public static double bangBandRPM = 150;
    public static double coastBandRPM = 40;
    public static double rpmTolerance = 100;

    public static double idleRPM = 3000;
    public static double normRPM = 3000;
    public static double maxRPM = 4500;
    public static double ticksPerRev = 28;
    public static double targetRPM = 0;

    public static double rpmSlope = 11.08557;
    public static double rpmIntercept = 2580;

    public static double nominalVoltage = 12.0;
    public static double minVoltage = 8.0;
    public static double voltageRefreshMs = 100;
    public static double lastPower = Double.NaN;

    public static double pollenPose = 0;
    public static double nectarPose = 0.5;
    public static double slidesPollenServoPos = 0;
    public static double slidesNectarServoPos = 0.5;
}