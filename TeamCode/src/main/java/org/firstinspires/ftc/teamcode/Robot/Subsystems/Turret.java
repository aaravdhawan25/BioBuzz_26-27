package org.firstinspires.ftc.teamcode.Robot.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utils.Constants.DiagnosticConstants;
import org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants;
import org.firstinspires.ftc.teamcode.Utils.Telem;

import static org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants.closeTol;
import static org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants.kP;
import static org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants.lastPosition;
import static org.firstinspires.ftc.teamcode.Utils.Constants.TurretConstants.slopeMultiplier;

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
                setServoTurretPosition(TurretConstants.turretForwardPos);
                break;
            case MATH:
                pointToGoal(
                        Robot.getTurretPosition(
                                Robot.getCurrentPosition()
                        )
                );

                break;
            case MATH_CAMERA:
                LimelightCamera.TagTarget tag = Robot.getTargetTag();
                if (tag == null || !tag.hasTarget) {
                    pointToGoal(
                            Robot.getTurretPosition(
                                    Robot.getCurrentPosition()
                            )
                    );

                } else{
                    if (Math.abs(tag.tX) > closeTol && Robot.isAuto) {
                        pointToGoal(
                                Robot.getTurretPosition(
                                        Robot.getCurrentPosition()
                                )
                        );
                        return;
                    }
                    pointToGoalCamera(tag);
                }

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

        double robotRelativeAngle = fieldRelativeAngle - cur.heading();

        while (robotRelativeAngle > Math.PI) robotRelativeAngle -= 2 * Math.PI;
        while (robotRelativeAngle < -Math.PI) robotRelativeAngle += 2 * Math.PI;

        double degAngle = Math.toDegrees(robotRelativeAngle);
        double servoPosition = TurretConstants.OFFSET + TurretConstants.slopeMultiplier * degAngle;
        setServoTurretPosition(servoPosition);

    }

    public void pointToGoalCamera(LimelightCamera.TagTarget tag) {

        if (tag == null || !tag.hasTarget) return;
        double tX = tag.tX;

        if (Math.abs(tX) < 0.5){
            return;
        }
        double deltaPos = tX * slopeMultiplier * kP;
        double step = Range.clip(-deltaPos, -TurretConstants.maxCameraStep, TurretConstants.maxCameraStep);

        setServoTurretPosition(lastPosition + step);

        Telem.addData("Math Camera", true);

    }

    public static double getTurretAngle(){
        double degrees = (TurretConstants.lastPosition - TurretConstants.OFFSET) / TurretConstants.slopeMultiplier;
        return Math.toRadians(degrees);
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
        MATH_CAMERA,
        TESTING
    }


}
