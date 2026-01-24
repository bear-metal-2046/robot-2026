package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

public class Indexer {
    private final IndexerSubsystem indexer;

    private final Trigger indexerOffTrigger;
    private boolean indexerOff = true;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOffTrigger = new Trigger(()-> indexerOff);
    }

    public Command turnOn(){
        return indexer.runOnce(()->
        {
            indexer.setAngularVelocity(INDEX_SPEED);
            indexerOff = false;
        });
    }

    public Command turnOff(){
        return indexer.runOnce(()->
        {
            indexer.stopMotor();
            indexerOff = true;
        });
    }

    public Trigger isOff() {
        return indexerOffTrigger;
    }

    //SysID Routines
    
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return indexer.indexerSysid.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return indexer.indexerSysid.dynamic(direction);
    }

    Command signalLoggerStart() {
        return Commands.runOnce(SignalLogger::start);
    }

    Command signalLoggerStop() {
        return Commands.runOnce(SignalLogger::stop);
    }
}
