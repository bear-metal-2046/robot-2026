package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

public class Indexer {
    private final IndexerSubsystem indexer;

    private final Trigger indexerOffTrigger;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOffTrigger = new Trigger(()-> indexer.getControlRequest() instanceof NeutralOut);
    }

    public Command turnOn(){
        return indexer.runOnce(()->
        {
            indexer.setAngularVelocity(INDEX_SPEED);
        });
    }

    public Command turnOff(){
        return indexer.runOnce(()->
        {
            indexer.stopMotor();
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
}
