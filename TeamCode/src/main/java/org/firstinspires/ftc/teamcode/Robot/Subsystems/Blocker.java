package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Utils.Constants.BlockerConstants;

public class Blocker implements Subsystem {
    Servo slidesServo, blockerServo;
    static BlockerState state = BlockerState.CLOSED;

    public Blocker(Servo blockerServo, Servo blockerRealServo){
        this.blockerServo = blockerRealServo;
        this.slidesServo = blockerServo;
    }

    public static BlockerState getState(){
        return state;
    }

    public void setState(BlockerState state){
        this.state = state;

        switch (state){
            case CLOSED:
                slidesServo.setPosition(BlockerConstants.blockerClosed);
                blockerServo.setPosition(BlockerConstants.realBlockerClosed);
                break;
            case OPEN:
                slidesServo.setPosition(BlockerConstants.blockerOpen);
                blockerServo.setPosition(BlockerConstants.realBlockerOpen);
                break;
        }

    }

    @Override
    public void periodic(){

    }

    public enum BlockerState {
        CLOSED,
        OPEN,

    }

}
