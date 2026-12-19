package org.firstinspires.ftc.teamcode.Robot;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Blocker;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.LimelightCamera;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoConstants;
import org.firstinspires.ftc.teamcode.Utils.AutoUtils.AutoPoseData;
import org.firstinspires.ftc.teamcode.Utils.Constants.BotConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.HardwareMapNames;
import org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

public class Robot {
    public List<LynxModule> hubs;
    VoltageSensor voltageSensor;
    public Intake intake;
    public Shooter shooter;

    public static LimelightCamera limelight;
    public Turret turret;
    public Follower follower;
    public Blocker blocker;
    DcMotorEx intakeMotor, transferMotor;
    DcMotorEx shooterMotor, shooterMotor2;
    Servo flowerRamp;
    Servo linearServo, blockerServo;
    Servo turretServoOne, turretServoTwo;
    String color;

    Servo limelightSwitch;
    Limelight3A limelight3A;
    public static boolean isAuto;
    public static boolean isRed;
    public static Pose currentPose = null;



    public Robot(HardwareMap map, Telemetry tel, String color, boolean isAuto){

        initRobot(map);

        hubs = map.getAll(LynxModule.class);
        for(LynxModule hub : hubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        this.color = color;
        this.isAuto = isAuto;
        this.isRed = color.equals("RED");


        intake = new Intake(intakeMotor, transferMotor, flowerRamp);
        shooter = new Shooter(shooterMotor, shooterMotor2, voltageSensor);
        blocker = new Blocker(linearServo, blockerServo);
        turret = new Turret(turretServoOne, turretServoTwo);
        limelight = new LimelightCamera(limelight3A, limelightSwitch, color);
        follower = Constants.create(map);

        if (!isAuto) {
            follower.setPose(currentPose != null ? currentPose : startPose(color));
        }

        Telem.init(tel);
        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(intake, shooter, blocker, turret, limelight);
    }

    public Robot(HardwareMap map, Telemetry tel){

        initRobot(map);

        hubs = map.getAll(LynxModule.class);
        for(LynxModule hub : hubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        intake = new Intake(intakeMotor, transferMotor, flowerRamp);
        shooter = new Shooter(shooterMotor, shooterMotor2, voltageSensor);
        blocker = new Blocker(linearServo, blockerServo);
        turret = new Turret(turretServoOne, turretServoTwo);
        limelight = new LimelightCamera(limelight3A, limelightSwitch, "RED");
        follower = Constants.create(map);

        if (!isAuto) {
            follower.setPose(currentPose != null ? currentPose : startPose(color));
        }

        Telem.init(tel);
        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(intake, shooter, blocker, turret, limelight);
    }

    private void initRobot(HardwareMap map){

        this.voltageSensor = map.voltageSensor.iterator().next();
        this.intakeMotor = map.get(DcMotorEx.class, HardwareMapNames.intakeMotorConfig);
        this.blockerServo = map.get(Servo.class, HardwareMapNames.blockerServoConfig);
        this.transferMotor = map.get(DcMotorEx.class, HardwareMapNames.transferMotorConfig);
        this.shooterMotor = map.get(DcMotorEx.class, HardwareMapNames.shooterMotorConfig);
        this.shooterMotor2 = map.get(DcMotorEx.class, HardwareMapNames.shooterMotor2Config);
        this.linearServo = map.get(Servo.class, HardwareMapNames.slidingTurretConfig);
        this.turretServoOne = map.get(Servo.class, HardwareMapNames.turretServo1Config);
        this.turretServoTwo = map.get(Servo.class, HardwareMapNames.turretServo2Config);
        this.limelightSwitch = map.get(Servo.class, HardwareMapNames.limelightSwitchConfig);
        this.limelight3A = map.get(Limelight3A.class, HardwareMapNames.limelightConfig);

        turretServoTwo.setDirection(Servo.Direction.REVERSE);
        turretServoOne.setDirection(Servo.Direction.REVERSE);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    }


    public void update(){
        CommandScheduler.getInstance().run();
        follower.update();

        currentPose = follower.pose();

        if(intake != null)
            Telem.addData("Intake State", intake.getState());
        if(shooter != null){
            Telem.addData("Shooter State", shooter.getShooterState());
            Telem.addData("Shooter Compression State", Shooter.getCompressionState());
        }
        if(turret != null)
            Telem.addData("Turret State", turret.getState());

        Telem.addData("Curr Pose", currentPose);

        Telem.addData("Dist. To Goal", getDistanceFromGoal(currentPose));
        Telem.update();
        for (LynxModule hub : hubs){
            hub.clearBulkCache();
        }
    }

    public void stop(){
        Pose pose = follower.pose();
        CommandScheduler.getInstance().reset();
        for (LynxModule hub : hubs){
            hub.clearBulkCache();
        }
        Robot.currentPose = pose;
    }

    public void resetPosition(){
        follower.setPose(PoseFactory.degrees().of(
                70.75,
                70.75,
                180));
        follower.manual(new DrivePowers(0, 0, 0));
    }
    public static double getDistanceFromGoal(Pose pose){
        Pose goalPose = Robot.getGoalPose();

        double dX = pose.x() - goalPose.x();
        double dY = pose.y() - goalPose.y();

        return Math.hypot(dX, dY);
    }

    public static Pose getCurrentPosition(){
        return currentPose != null ? currentPose : new Pose(0, 0, 0);
    }

    public static Pose getGoalPose(){
        if (isRed && getCurrentPosition().y() < BotConstants.switchLine){
            return new Pose(BotConstants.redGoalPoseX,BotConstants.redGoalPoseStartY);
        }
        if (isRed && getCurrentPosition().y() > BotConstants.switchLine){
            return new Pose(BotConstants.redGoalPoseX, BotConstants.redGoalPoseTipY);
        }
        if (!isRed && getCurrentPosition().y() < BotConstants.switchLine){
            return new Pose(BotConstants.blueGoalPoseX, BotConstants.blueGoalPoseTipY);
        }

        return new Pose(BotConstants.blueGoalPoseX, BotConstants.blueGoalPoseStartY);
    }

    public static Pose startPose(String color) {
        return PoseFactory.degrees().of(
                AutoPoseData.mirrorX(AutoConstants.startX, color),
                AutoPoseData.mirrorY(AutoConstants.startY, color),
                AutoPoseData.mirrorHeading(AutoConstants.startHeading, color));
    }

    public static Pose getTurretPosition(Pose cur) {
        double heading = cur.heading();
        double turretX = (Blocker.getState() == Blocker.BlockerState.OPEN) ? (cur.x()
                + TurretConstants.turretXOFFSET * Math.cos(heading)
                - TurretConstants.turretYOFFSET * Math.sin(heading)) : cur.x()
                + TurretConstants.turretXSecondOFFSET * Math.cos(heading)
                - TurretConstants.turretYSecondOFFSET * Math.sin(heading);
        double turretY = (Blocker.getState() == Blocker.BlockerState.OPEN) ? (cur.y()
                + TurretConstants.turretXOFFSET * Math.sin(heading)
                + TurretConstants.turretYOFFSET * Math.cos(heading)) : cur.y()
                + TurretConstants.turretXSecondOFFSET * Math.sin(heading)
                + TurretConstants.turretYSecondOFFSET * Math.cos(heading);

        return new Pose(turretX, turretY, heading);
    }

    public static LimelightCamera.TagTarget getTargetTag(){
        if (limelight == null){
            return null;
        }
        return limelight.getTarget();
    }

}
