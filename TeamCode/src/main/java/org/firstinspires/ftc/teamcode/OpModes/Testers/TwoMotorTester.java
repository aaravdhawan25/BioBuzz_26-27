package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
@Config
@TeleOp
public class TwoMotorTester extends LinearOpMode {

    public static String motorHmName = "";
    public static String motorHmName2 = "";
    public static double motorPower = 0;
    public static double motorPower2 = 0;
    DcMotorEx motor1, motor2;


    @Override
    public void runOpMode() throws InterruptedException {

        motor1 = hardwareMap.get(DcMotorEx.class, motorHmName);
        motor2 = hardwareMap.get(DcMotorEx.class, motorHmName2);

        waitForStart();
        while (opModeIsActive()){
            motor1.setPower(motorPower);
            motor2.setPower(motorPower2);
        }

    }


}
