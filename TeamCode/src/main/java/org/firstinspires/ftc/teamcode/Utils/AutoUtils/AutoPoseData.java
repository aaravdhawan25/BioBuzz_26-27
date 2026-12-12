package org.firstinspires.ftc.teamcode.Utils.AutoUtils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class AutoPoseData {

    public static Pose startPose = new Pose(AutoConstants.startX, AutoConstants.startY, Math.toRadians(AutoConstants.startHeading));

    public static Pose gardenPose = new Pose(AutoConstants.gardenX, AutoConstants.gardenY, Math.toRadians(AutoConstants.gardenHeading));

    public static Pose launchPose = new Pose(AutoConstants.launchX, AutoConstants.launchY, Math.toRadians(AutoConstants.launchHeading));
    public static Pose gardenToLaunchControl = new Pose(AutoConstants.gardenToLaunchContX, AutoConstants.gardenToLaunchContY, 0);

    public static Pose allianceDepartPose = new Pose(AutoConstants.launchX, AutoConstants.launchY, Math.toRadians(AutoConstants.allianceDepartHeading));
    public static Pose allianceIntakePose = new Pose(AutoConstants.allianceIntakeX, AutoConstants.allianceIntakeY, Math.toRadians(AutoConstants.allianceIntakeHeading));
    public static Pose allianceIntakeControl = new Pose(AutoConstants.allianceIntakeContX, AutoConstants.allianceIntakeContY, 0);

    public static Pose parkPose = new Pose(AutoConstants.parkX, AutoConstants.parkY, Math.toRadians(AutoConstants.parkHeading));
    public static Pose parkControl = new Pose(AutoConstants.parkContX, AutoConstants.parkContY, 0);

    public static double mirrorX(double x, String color) {
        return color.equals("BLUE") ? 141.5 - x : x;
    }
    public static double mirrorY(double y, String color) {
        return color.equals("BLUE") ? 141.5 - y : y;
    }
    public static double mirrorHeading(double deg, String color) {
        return color.equals("BLUE") ? deg + 180 : deg;
    }
    public static Pose mirror(Pose p, String color) {
        return color.equals("BLUE") ? new Pose(141.5 - p.x(), 141.5 - p.y(), Math.toRadians(Math.toDegrees(p.heading()) + 180)) : p;
    }
}