package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.HiveVision.BallTracker;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.LimelightConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;

import java.util.ArrayList;

public class LimelightCamera implements Subsystem {

    public static class TagTarget {
        public boolean hasTarget = false;
        public double tX = 0;
        public double tY = 0;
        public double distance = 0;
        public int tagsSeen = 0;
        public boolean cellUp = false;
    }

    Limelight3A limelight3A;
    Servo limelightSwitcher;
    String color;

    LimelightState state = LimelightState.HIVE;

    private TagTarget target = new TagTarget();
    private BallTracker ballTracker;
    private BallTracker.Sighting elementTarget = null;

    private ElapsedTime timer = new ElapsedTime();
    private double lastSeenTime = 0;

    private ArrayList<Pose> recentPoses = new ArrayList<>();
    private ArrayList<Double> recentTimes = new ArrayList<>();

    public LimelightCamera(Limelight3A limelight3A, Servo limelightSwitcher, String color){
        this.limelight3A = limelight3A;
        this.limelightSwitcher = limelightSwitcher;
        this.color = color;

        ballTracker = new BallTracker(limelight3A);
        ballTracker.setAllowedClasses(
                BallTracker.CLASS_YELLOW_NEUTRAL,
                color.equals("RED") ? BallTracker.CLASS_RED : BallTracker.CLASS_BLUE
        );

        setState(LimelightState.HIVE);
        limelight3A.start();
    }

    public void setState(LimelightState state){
        this.state = state;

        switch (state){
            case HIVE:
                double alliance = color.equals("RED") ? 1 : 0;

                limelightSwitcher.setPosition(LimelightConstants.limelightHivePos);
                limelight3A.pipelineSwitch(LimelightConstants.hivePipelineIndex);
                limelight3A.updatePythonInputs(new double[]{alliance});
                break;
            case ELEMENT:
                limelightSwitcher.setPosition(LimelightConstants.limelightElementPos);
                limelight3A.pipelineSwitch(LimelightConstants.elementPipelineIndex);
                ballTracker.reset();
                break;
        }
    }

    public LimelightState getState(){
        return state;
    }

    public TagTarget getTarget(){
        return target;
    }

    public BallTracker.Sighting getElementTarget(){
        return elementTarget;
    }

    public BallTracker getBallTracker(){
        return ballTracker;
    }

    @Override
    public void periodic(){
        LLResult result = limelight3A.getLatestResult();

        switch (state){
            case HIVE:
                double[] data = getHiveData(result);
                updateTarget(result, data);
                savePose(data);
                elementTarget = null;
                break;
            case ELEMENT:
                updateTarget(null, null);
                savePose(null);
                updateElement(result);
                break;
        }

        updateTelemetry();
    }

    private double[] getHiveData(LLResult result){
        if (result == null || !result.isValid()){
            return null;
        }
        if (result.getPipelineIndex() != LimelightConstants.hivePipelineIndex){
            return null;
        }
        if (result.getStaleness() > LimelightConstants.maxStalenessMs){
            return null;
        }

        double[] data = result.getPythonOutput();
        if (data == null || data.length < LimelightConstants.dataLength){
            return null;
        }
        return data;
    }

    private void updateTarget(LLResult result, double[] data){
        double time = timer.milliseconds();

        if (data != null && data[LimelightConstants.validIndex] == 1){
            target.hasTarget = true;
            target.tX = result.getTx();
            target.tY = result.getTy();
            target.tagsSeen = (int) data[LimelightConstants.tagsSeenIndex];

            if (data[LimelightConstants.poseValidIndex] == 1){
                target.distance = data[LimelightConstants.distanceIndex];
                target.cellUp = data[LimelightConstants.cellUpIndex] == 1;
            }

            if (data[LimelightConstants.heldIndex] == 0){
                lastSeenTime = time;
            }
            return;
        }

        if (time - lastSeenTime < LimelightConstants.targetHoldMs){
            return;
        }

        target.hasTarget = false;
        target.tagsSeen = 0;
        target.distance = 0;
    }

    private void savePose(double[] data){
        double time = timer.milliseconds();

        while (!recentTimes.isEmpty() && time - recentTimes.get(0) > LimelightConstants.zeroWindowMs){
            recentTimes.remove(0);
            recentPoses.remove(0);
        }

        if (!isGoodPose(data)){
            return;
        }

        double turret = Turret.getTurretAngle();
        double heading = getHeading(data, turret);
        double cameraAngle = heading + turret;

        double robotX = data[LimelightConstants.cameraXIndex] - getCameraOffsetX(cameraAngle);
        double robotY = data[LimelightConstants.cameraYIndex] - getCameraOffsetY(cameraAngle);

        recentPoses.add(new Pose(robotX, robotY, heading));
        recentTimes.add(time);
    }

    private boolean isGoodPose(double[] data){
        if (data == null || data[LimelightConstants.poseValidIndex] == 0){
            return false;
        }
        if (data[LimelightConstants.tagsSeenIndex] < LimelightConstants.minTags){
            return false;
        }
        if (data[LimelightConstants.fitErrorIndex] > LimelightConstants.maxReprojErrPx){
            return false;
        }
        return data[LimelightConstants.distanceIndex] <= LimelightConstants.maxDistance;
    }

    private double getHeading(double[] data, double turret){
        double odometryHeading = Robot.getCurrentPosition().heading();
        double cameraHeading = angleWrap(Math.toRadians(data[LimelightConstants.cameraYawIndex]) - turret
                - Math.toRadians(LimelightConstants.camYawOffsetDeg));

        if (!LimelightConstants.correctHeading){
            return odometryHeading;
        }
        if (data[LimelightConstants.distanceIndex] > LimelightConstants.headingMaxDistIn){
            return odometryHeading;
        }
        if (Math.abs(Math.toDegrees(angleWrap(cameraHeading - odometryHeading))) > LimelightConstants.maxHeadingErrDeg){
            return odometryHeading;
        }
        return cameraHeading;
    }

    public Pose getZeroPose(){
        if (recentPoses.size() < LimelightConstants.zeroMinFrames){
            return null;
        }

        double sumX = 0;
        double sumY = 0;
        double sumSin = 0;
        double sumCos = 0;

        for (Pose pose : recentPoses){
            sumX += pose.x();
            sumY += pose.y();
            sumSin += Math.sin(pose.heading());
            sumCos += Math.cos(pose.heading());
        }

        int count = recentPoses.size();
        return new Pose(sumX / count, sumY / count, Math.atan2(sumSin, sumCos));
    }

    private void updateElement(LLResult result){
        if (result == null || result.getPipelineIndex() != LimelightConstants.elementPipelineIndex){
            ballTracker.reset();
            elementTarget = null;
            return;
        }
        elementTarget = ballTracker.update();
    }

    private double getCameraOffsetX(double cameraAngle){
        return getTurretOffsetX()
                + Math.cos(cameraAngle) * LimelightConstants.camFromPivotX
                - Math.sin(cameraAngle) * LimelightConstants.camFromPivotY;
    }

    private double getCameraOffsetY(double cameraAngle){
        return getTurretOffsetY()
                + Math.sin(cameraAngle) * LimelightConstants.camFromPivotX
                + Math.cos(cameraAngle) * LimelightConstants.camFromPivotY;
    }

    private double getTurretOffsetX(){
        return Robot.getTurretPosition(Robot.getCurrentPosition()).x() - Robot.getCurrentPosition().x();
    }

    private double getTurretOffsetY(){
        return Robot.getTurretPosition(Robot.getCurrentPosition()).y() - Robot.getCurrentPosition().y();
    }

    private double angleWrap(double angle){
        while (angle > Math.PI){
            angle -= 2 * Math.PI;
        }
        while (angle < -Math.PI){
            angle += 2 * Math.PI;
        }
        return angle;
    }

    private void updateTelemetry(){
        Telem.addData("LL State", state);

        switch (state){
            case HIVE:
                Telem.addData("LL Has Target", target.hasTarget);
                Telem.addData("LL Zero Frames", recentPoses.size());
                Telem.addData("LL Zero Pose", getZeroPose());

                if (target.hasTarget){
                    Telem.addData("LL tx", target.tX);
                    Telem.addData("LL ty", target.tY);
                    Telem.addData("LL Tags", target.tagsSeen);
                    Telem.addData("LL Distance", target.distance);
                    Telem.addData("LL Cell Up", target.cellUp);
                }
                break;
            case ELEMENT:
                Telem.addData("LL Element Found", elementTarget != null);

                if (elementTarget != null){
                    Telem.addData("LL Element Class", elementTarget.classId);
                    Telem.addData("LL Element tx", elementTarget.txDeg);
                    Telem.addData("LL Element Distance", elementTarget.distIn);
                }
                break;
        }
    }

    public enum LimelightState {
        HIVE,
        ELEMENT
    }
}