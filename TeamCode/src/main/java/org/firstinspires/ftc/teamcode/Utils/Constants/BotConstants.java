package org.firstinspires.ftc.teamcode.Utils.Constants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoConstants;
import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoPoseData;

@Config
public class BotConstants {

    public static double blueGoalPoseX = 84.00;
    public static double blueGoalPoseStartY = 82.00;
    public static double blueGoalPoseTipY = 60.00;
    public static double redGoalPoseX = 58.00;
    public static double redGoalPoseStartY = 60.00;
    public static double redGoalPoseTipY = 82.00;
    public static double switchLine = 70;

    public static String color = "RED";
    public static Pose startPose = new Pose(AutoPoseData.mirrorX(AutoConstants.startX, color),
                                            AutoPoseData.mirrorY(AutoConstants.startY, color),
                                            AutoPoseData.mirrorHeading(AutoConstants.startHeading, color)
                                    );

}
