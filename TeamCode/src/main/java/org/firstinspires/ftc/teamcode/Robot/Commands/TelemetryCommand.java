package org.firstinspires.ftc.teamcode.Robot.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.InstantCommand;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;

public class TelemetryCommand extends CommandBase {
    public static final Map<String, Supplier<Object>> lines = new LinkedHashMap<>();
    private final Map<String, Supplier<Object>> toAdd = new LinkedHashMap<>();

    public TelemetryCommand(String label, Supplier<Object> value) {
        add(label, value);
    }

    public TelemetryCommand add(String label, Supplier<Object> value) {
        toAdd.put(label, value);
        return this;
    }

    @Override
    public void initialize() {
        lines.putAll(toAdd);
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public boolean runsWhenDisabled() {
        return true;
    }

    public static InstantCommand removeCommand(String label) {
        return new InstantCommand(() -> lines.remove(label));
    }
}