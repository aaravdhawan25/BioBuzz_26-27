package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;

public class Shooter implements Subsystem {

    DcMotorEx shooterMotor, shooterMotor2;
    ShooterStates shooterStates = ShooterStates.OFF;
    public static CompressionStates compressionStates = CompressionStates.POLLEN;

    private double targetRPM = 0;
    public Shooter(DcMotorEx shooterMotor, DcMotorEx shooterMotor2){
        this.shooterMotor = shooterMotor;
        this.shooterMotor2 = shooterMotor2;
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
                setShooterPower(getRpm(Robot.getDistanceFromGoal(Robot.getCurrentPosition())));
                break;
            case TESTING:
                setShooterPower(DiagnosticConstants.shooterTestingRPM);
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
    public void setShooterPower(double rpm){

        double velocity = Math.abs(shooterMotor.getVelocity());
        double currentRPM = toRPM(velocity);
        targetRPM = rpm;

        if (currentRPM <= rpm){
            shooterMotor.setPower(1);
            shooterMotor2.setPower(1);
        } else if (currentRPM > rpm){
            shooterMotor.setPower(0);
            shooterMotor2.setPower(0);
        }

        Telem.addData("Shooter Current RPM", currentRPM);
        Telem.addData("Shooter Target RPM", rpm);

    }

    public double getRpm(double x){
        return 11.08557*x+2500;
    }

    public double getCurrentRPM(){
        return toRPM(shooterMotor.getVelocity());
    }

    public enum ShooterStates {
        NORMAL,
        MATH,
        OFF,
        TESTING
    }

    public enum CompressionStates {
        POLLEN,
        NECTAR
    }

}
