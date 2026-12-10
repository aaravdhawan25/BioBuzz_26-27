package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.IntakeConstants;

public class Intake implements Subsystem {

    DcMotorEx intakeMotor, transferMotor;
//    Servo flowerRamp;
    IntakeStates states = IntakeStates.OFF;
    RampStates state;
    public Intake(DcMotorEx intakeMotor, DcMotorEx transferMotor, Servo flowerRamp){
        this.intakeMotor = intakeMotor;
        this.transferMotor = transferMotor;
//        this.flowerRamp = flowerRamp;
    }

    public IntakeStates getState(){
        return states;
    }
    public RampStates getRampState(){
        return state;
    }

    public void setState(IntakeStates states){
        this.states = states;

        switch (states){
            case ON:
                intakeMotor.setPower(IntakeConstants.intakeOnPower);
                transferMotor.setPower(IntakeConstants.intakeOnPower);
                break;
            case OFF:
                intakeMotor.setPower(IntakeConstants.intakeOffPower);
                transferMotor.setPower(IntakeConstants.intakeOffPower);
                break;
            case REVERSE:
                intakeMotor.setPower(IntakeConstants.intakeReversePower);
                transferMotor.setPower(IntakeConstants.intakeReversePower);
                break;
            case TESTING:
                intakeMotor.setPower(
                        DiagnosticConstants.isIntake ? IntakeConstants.intakeOnPower : IntakeConstants.intakeOffPower
                );
                transferMotor.setPower(
                        DiagnosticConstants.isTransfer ? IntakeConstants.intakeOnPower : IntakeConstants.intakeOffPower
                );

        }

    }

    public void setState(RampStates state){
        this.state = state;

        switch (state){
            case DEPLOYED:
//                flowerRamp.setPosition(IntakeConstants.rampDeployedPosition);
                break;
            case RETRACTED:
//                flowerRamp.setPosition(IntakeConstants.rampRetractedPosition);
                break;
        }
    }

    @Override
    public void periodic(){

    }

    public enum IntakeStates {
        ON,
        OFF,
        REVERSE,
        TESTING
    }

    public enum RampStates {
        DEPLOYED,
        RETRACTED
    }

}
