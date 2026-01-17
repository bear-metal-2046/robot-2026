package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

public class Indexer {
    private final IndexerSubsystem indexer;

    private final Trigger indexerOffTrigger;
    private boolean indexerOff = true;
    private final Trigger RPMControlEnabled;
    //private final Trigger percentageControlEnabled;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOffTrigger = new Trigger(()-> indexerOff);
        RPMControlEnabled = new Trigger(() -> SmartDashboard.getBoolean(INDEXER_RPM_DASHBOARD_KEY,true));
        //percentageControlEnabled = new Trigger(()->SmartDashboard.getBoolean(INDEXER_PERCENT_TOGGLE_KEY,false));
    }

    //takes in a double from 0-1, must be canceled
    //public Command setPercentageControl(DoubleSupplier doubleSupplier) {
    //    return indexer.run(() -> indexer.setVoltage(
    //            Volts.of(doubleSupplier.getAsDouble() *
    //                    SmartDashboard.getNumber(INDEXER_VOLTAGE_DASHBOARD_KEY,SET_VOLTAGE_DEFAULT.in(Volts))))
    //    );
    //}

    public Command turnOn(){
        return Commands.either(indexer.runOnce(()->indexer.setVoltage(
                        Volts.of(SmartDashboard.getNumber(INDEXER_VOLTAGE_DASHBOARD_KEY,SET_VOLTAGE_DEFAULT.in(Volts))))),
                indexer.runOnce(()->indexer.setAngularVelocity(
                        RPM.of(SmartDashboard.getNumber(INDEXER_RPM_DASHBOARD_KEY,SET_RPM_DEFAULT.in(RPM))))),
                RPMControlEnabled.negate())
            .andThen(Commands.runOnce(() -> indexerOff = false));
    }
    public Command turnOff(){
        return indexer.runOnce(indexer::stopMotor).andThen(Commands.runOnce(() -> indexerOff = true));
    }

    public Trigger isOff() {
        return indexerOffTrigger;
    }

    //public Trigger percentageControlEnabled() {
    //    return percentageControlEnabled;
    //}
}
