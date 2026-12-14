package org.firstinspires.ftc.teamcode.Utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.Commands.TelemetryCommand;

import java.util.Map;
import java.util.function.Supplier;

public class Telem {
    public static MultipleTelemetry telemetry;

    public static void init(Telemetry tel){
        tel.setCaptionValueSeparator(": ");
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), tel);
        TelemetryCommand.lines.clear();
    }

    public static void update(){
        for (Map.Entry<String, Supplier<Object>> line : TelemetryCommand.lines.entrySet()) {
            telemetry.addData(line.getKey(), line.getValue().get());
        }
        telemetry.update();
    }

    public static void addData(String str, Object obj){
        telemetry.addData(str, obj);
    }
    public static void addLine(String str){
        telemetry.addLine(str);
    }

    public static void addData(String str, String format, Object args){
        telemetry.addData(str,format,args);
    }




}
