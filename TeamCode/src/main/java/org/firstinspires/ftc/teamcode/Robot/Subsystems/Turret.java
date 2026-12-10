package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants;
import static org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants.lastPosition;

public class Turret implements Subsystem {

    Servo turretServoOne, turretServoTwo;
    TurretState state = TurretState.FORWARD;
    public Turret(Servo turretServoOne, Servo turretServoTwo){
        this.turretServoOne = turretServoOne;
        this.turretServoTwo = turretServoTwo;
    }

    public TurretState getState(){
        return state;
    }

    public void setState(TurretState state){
        this.state = state;
        switch (state){
            case FORWARD:
                setServoTurretPosition(lastPosition);
                break;
            case MATH:
                pointToGoal(
                        Robot.getTurretPosition(
                                Robot.getCurrentPosition()
                        )
                );
                break;
            case TESTING:
                if (DiagnosticConstants.turretAuto){
                    pointToGoal(
                            Robot.getTurretPosition(
                                    Robot.getCurrentPosition()
                            )
                    );
                } else {
                    setServoTurretPosition(DiagnosticConstants.turretManualPos);
                }
                break;

        }
    }

    @Override
    public void periodic(){
        setState(state);
    }

    public void pointToGoal(Pose cur) {
        Pose hive = Robot.getGoalPose();
        double fieldRelativeAngle = Math.atan2(
                hive.y() - cur.y(),
                hive.x() - cur.x()
        );

        double robotRelativeAngle = fieldRelativeAngle - cur.heading() - Math.PI;

        while (robotRelativeAngle > Math.PI) robotRelativeAngle -= 2 * Math.PI;
        while (robotRelativeAngle < -Math.PI) robotRelativeAngle += 2 * Math.PI;

        double degAngle = Math.toDegrees(robotRelativeAngle);
        double servoPosition = TurretConstants.OFFSET + TurretConstants.slopeMultiplier * degAngle;
        setServoTurretPosition(servoPosition);

    }

    public void setServoTurretPosition(double pos){
        pos = Range.clip(pos, 0, 1);
        lastPosition = pos;
        turretServoOne.setPosition(pos);
        turretServoTwo.setPosition(pos);
    }

    public enum TurretState {
        FORWARD,
        MATH,
        TESTING
    }


}
