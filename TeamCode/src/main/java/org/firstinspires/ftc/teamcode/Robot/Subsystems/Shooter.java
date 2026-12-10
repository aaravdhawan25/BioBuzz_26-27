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
            case MATH:
                break;




        }

    }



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
    public void setLinearShooterPosition(double pos){
        linearServo.setPosition(pos);
    }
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
        MATH,
        ON,
        OFF,
    }

    public enum CompressionStates {
        POLLEN,
        NECTAR
    }

}
