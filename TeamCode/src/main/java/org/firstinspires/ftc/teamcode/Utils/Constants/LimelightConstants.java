package org.firstinspires.ftc.teamcode.Utils.Constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class LimelightConstants {

    public static double limelightHivePos = 0;
    public static double limelightElementPos = 0.5;
    public static int hivePipelineIndex = 3;
    public static int elementPipelineIndex = 1;
    public static double camFromPivotX = 0;
    public static double camFromPivotY = 0;
    public static double camYawOffsetDeg = 0;
    public static long maxStalenessMs = 100;
    public static double targetHoldMs = 250;

    public static int minTags = 3;
    public static double maxReprojErrPx = 2.0;
    public static double maxDistance = 90;

    public static double zeroWindowMs = 500;
    public static int zeroMinFrames = 5;

    public static boolean correctHeading = true;
    public static double headingMaxDistIn = 60;
    public static double maxHeadingErrDeg = 180;

    public static int validIndex = 0;
    public static int tagsSeenIndex = 1;
    public static int heldIndex = 6;
    public static int poseValidIndex = 9;
    public static int cameraXIndex = 10;
    public static int cameraYIndex = 11;
    public static int cameraYawIndex = 13;
    public static int fitErrorIndex = 14;
    public static int distanceIndex = 15;
    public static int cellUpIndex = 16;
    public static int dataLength = 17;

}