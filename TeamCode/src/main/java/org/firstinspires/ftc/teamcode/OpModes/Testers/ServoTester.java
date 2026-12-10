package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
@Config
@TeleOp
public class ServoTester extends LinearOpMode {

    public static String servo1HmName = "";
    public static double servoPos = 0;
    private static Servo servo1;


    @Override
    public void runOpMode() throws InterruptedException {
        servo1 = hardwareMap.get(Servo.class, servo1HmName);

        waitForStart();
        while (opModeIsActive()){
            servo1.setPosition(servoPos);
        }

    }

}
