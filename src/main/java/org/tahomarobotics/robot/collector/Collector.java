package org.tahomarobotics.robot.collector;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;

public class Collector {
    private final CollectorSubsystem collector;

    public Collector() {
        this(new CollectorSubsystem());
    }

    Collector(CollectorSubsystem collector) {
        this.collector = collector;
    }

    public Command dynamicPercentageControl(DoubleSupplier speedPercentage) {
        return collector.run(() -> collector.setPercentageOutput(speedPercentage.getAsDouble()));
    }

    public void setDefaultCommand(Command defaultCommand) {
        collector.setDefaultCommand(defaultCommand);
    }
}
