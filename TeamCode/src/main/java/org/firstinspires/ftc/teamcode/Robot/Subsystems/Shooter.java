package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.kD;
import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.kF;
import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.kI;
import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.kP;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.V3Constants;
import org.firstinspires.ftc.teamcode.Utils.Telem;

public class Shooter implements Subsystem {

    DcMotorEx shooterMotor, shooterMotor2;
    RevColorSensorV3 sensorV3;
    Servo linearServo;
    ShooterStates shooterStates = ShooterStates.OFF;
    public static CompressionStates compressionStates = CompressionStates.POLLEN;

    private double targetRPM = 0;
    PIDFController shooterPIDController;
    public Shooter(DcMotorEx shooterMotor, DcMotorEx shooterMotor2, Servo linearServo, RevColorSensorV3 sensorV3){
        this.shooterMotor = shooterMotor;
        this.shooterMotor2 = shooterMotor2;
        this.linearServo = linearServo;
        this.sensorV3 = sensorV3;
        this.shooterPIDController = new PIDFController(kP, kI, kD, kF);
        this.shooterPIDController.setTolerance(10);
    }

    public ShooterStates getShooterState(){
        return shooterStates;
    }

    public static CompressionStates getCompressionState(){
        return compressionStates;
    }

    public void setState(ShooterStates states){
        this.shooterStates = states;

        switch (states){
            case OFF:
                setShooterPower(ShooterConstants.idleRPM);
                break;
            case NORMAL:
                setShooterPower(ShooterConstants.normRPM);
                break;
            case ON:
                break;
            case MATH_NECTAR:
//                calculateRPMNectar(Robot.getDistanceFromGoal(Robot.currentPose));
                break;
            case MATH_POLLEN:
//                calculateRPMPollen(Robot.getDistanceFromGoal(Robot.currentPose));
                break;




        }

    }

//    public void setState(CompressionStates state){
//        this.compressionStates = state;
//
//        switch (state){
//            case NECTAR:
//                setCompressionControl(ShooterConstants.nectarPose);
//                setLinearShooterPosition(ShooterConstants.slidesNectarServoPOS);
//                if (getShooterState() != ShooterStates.OFF && getShooterState()!= ShooterStates.NORMAL){
//                    setState(ShooterStates.MATH_NECTAR);
//                }
//                break;
//
//            case POLLEN:
//                setCompressionControl(ShooterConstants.pollenPose);
//                setLinearShooterPosition(ShooterConstants.slidesPollenServoPOS);
//                if (getShooterState() != ShooterStates.OFF && getShooterState()!= ShooterStates.NORMAL){
//                    setState(ShooterStates.MATH_POLLEN);
//                }
//                break;
//
//        }
//
//    }

    @Override
    public void periodic(){
//        classifyBall();
        setState(shooterStates);
    }

    public double toRPM(double tps){
        return tps * 60.0 / ShooterConstants.TICKS_PER_REV;
    }

    public boolean atTargetSpeed(){
        return Math.abs(targetRPM - getCurrentRPM()) <= 100 && getShooterState() != ShooterStates.OFF;
    }

//    public void setCompressionControl(double pos){
//        compressionControl.setPosition(pos);
//    }

    public void setLinearShooterPosition(double pos){
        linearServo.setPosition(pos);
    }

//    public void classifyBall() {
//        CompressionStates lastState = getCompressionState();
//        int r = sensorV3.red(), g = sensorV3.green(), b = sensorV3.blue();
//        double total = r + g + b;
//
//        double rf = r / total, gf = g / total, bf = b / total;
//
//        if(total < V3Constants.totalRGB){
//            setState(lastState);
//        }
//
//        if (rf > V3Constants.redFractionPollen && gf > V3Constants.greenFractionPollen){
//            setState(CompressionStates.POLLEN);
//        }
//        if (rf > V3Constants.redFractionNectar || bf > V3Constants.blueFractionNectar) {
//            setState(CompressionStates.NECTAR);
//        }
//
//    }
//    public double calculateRPMNectar(double distance){
//        return -0.105746 * Math.pow(distance, 2) +32.33112*distance +1558.21332;
//    }
//
//    public double calculateRPMPollen(double distance){
//        return -0.105746 * Math.pow(distance, 2) +32.33112*distance +1558.21332;
//    }

    public void setShooterPower(double rpm){

        double velocity = Math.abs(shooterMotor.getVelocity());
        double currentRPM = toRPM(velocity);
        targetRPM = rpm;

        if (currentRPM <= rpm){
            shooterMotor.setPower(1);
        } else if (currentRPM > rpm){
            shooterMotor.setPower(0);
        }

        Telem.addData("Shooter Current RPM", currentRPM);
        Telem.addData("Shooter Target RPM", rpm);

    }

    public double getCurrentRPM(){
        return toRPM(shooterMotor.getVelocity());
    }

    public enum ShooterStates {
        NORMAL,
        MATH_POLLEN,
        MATH_NECTAR,
        ON,
        OFF,
    }

    public enum CompressionStates {
        POLLEN,
        NECTAR
    }

}
