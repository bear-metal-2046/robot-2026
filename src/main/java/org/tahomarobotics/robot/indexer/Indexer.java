package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.Volts;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_VOLTAGE_DASHBOARD_KEY;
import static org.tahomarobotics.robot.indexer.IndexerConstants.SET_VOLTAGE_DEFAULT;

public class Indexer  {
    private final IndexerSubsystem indexer;

    public final Trigger indexerOff;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOff = new Trigger(()-> !(indexer.getMotorControlRequest() instanceof NeutralOut));
    }

    public Command turnOn(){
        return Commands.runOnce(()->indexer.setVoltage(
                Volts.of(SmartDashboard.getNumber(INDEXER_VOLTAGE_DASHBOARD_KEY,SET_VOLTAGE_DEFAULT.in(Volts)))),
                indexer);
    }
    public Command turnOff(){
        return Commands.runOnce(indexer::stopMotor, indexer);
    }

    public Trigger isOff() {
        return indexerOff;
    }
}
