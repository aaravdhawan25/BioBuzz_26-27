package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.lastPower;
import static org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants.targetRPM;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;

public class Shooter implements Subsystem {

    private final DcMotorEx shooterMotor, shooterMotor2;
    private final VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private ShooterStates shooterState = ShooterStates.OFF;
    public static CompressionStates compressionState = CompressionStates.POLLEN;

    private double voltage = ShooterConstants.nominalVoltage;

    public Shooter(DcMotorEx shooterMotor, DcMotorEx shooterMotor2, VoltageSensor voltageSensor){
        this.shooterMotor = shooterMotor;
        this.shooterMotor2 = shooterMotor2;
        this.voltageSensor = voltageSensor;
    }

    @Override
    public void periodic(){
        setState(shooterState);
    }

    public void setState(ShooterStates state){
        this.shooterState = state;

        switch (state){
            case OFF:
                setShooterRPM(ShooterConstants.idleRPM);
                break;
            case NORMAL:
                setShooterRPM(ShooterConstants.normRPM);
                break;
            case MATH:
                setShooterRPM(getRpm(Robot.getDistanceFromGoal(Robot.getCurrentPosition())));
                break;
            case TESTING:
                setShooterRPM(DiagnosticConstants.shooterTestingRPM);
                break;
        }
    }

    public void setShooterRPM(double rpm){
        targetRPM = Range.clip(rpm, 0, ShooterConstants.maxRPM);

        double currentRPM = getCurrentRPM();
        double power = Range.clip(calculatePower(currentRPM), 0, 1);

        setPower(power);

        Telem.addData("Shooter Current RPM", currentRPM);
        Telem.addData("Shooter Target RPM", targetRPM);
        Telem.addData("Shooter Power", power);
    }

    private double calculatePower(double currentRPM){
        if (targetRPM <= 0) return 0;

        double error = targetRPM - currentRPM;

        if (error > ShooterConstants.bangBandRPM) return 1;
        if (error < -ShooterConstants.coastBandRPM) return 0;

        return ShooterConstants.kF * targetRPM * (ShooterConstants.nominalVoltage / getVoltage())
                + ShooterConstants.kP * error;
    }

    private void setPower(double power){
        if (power == lastPower) return;

        shooterMotor.setPower(power);
        shooterMotor2.setPower(power);
        lastPower = power;
    }

    private double getVoltage(){
        if (voltageTimer.milliseconds() > ShooterConstants.voltageRefreshMs){
            voltage = Math.max(voltageSensor.getVoltage(), ShooterConstants.minVoltage);
            voltageTimer.reset();
        }
        return voltage;
    }

    public boolean atTargetSpeed(){
        return shooterState != ShooterStates.OFF
                && Math.abs(targetRPM - getCurrentRPM()) <= ShooterConstants.rpmTolerance;
    }

    public double getRpm(double distance){
        return ShooterConstants.rpmSlope * distance + ShooterConstants.rpmIntercept;
    }

    public double getCurrentRPM(){
        return toRPM(Math.abs(shooterMotor.getVelocity()));
    }

    public double getTargetRPM(){
        return targetRPM;
    }

    public double toRPM(double tps){
        return tps * 60.0 / ShooterConstants.ticksPerRev;
    }

    public ShooterStates getShooterState(){
        return shooterState;
    }

    public static CompressionStates getCompressionState(){
        return compressionState;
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