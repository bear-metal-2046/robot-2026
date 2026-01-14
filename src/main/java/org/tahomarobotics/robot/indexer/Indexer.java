package org.tahomarobotics.robot.indexer;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;

public class Indexer {
    private final IndexerSubsystem indexer;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    Indexer(IndexerSubsystem indexer) {
        this.indexer = indexer;
    }

    public Command dynamicPercentageControl(DoubleSupplier speedPercentage) {
        return indexer.run(() -> indexer.setPercentageOutput(speedPercentage.getAsDouble()));
    }

    public void setDefaultCommand(Command defaultCommand) {
        indexer.setDefaultCommand(defaultCommand);
    }
}
