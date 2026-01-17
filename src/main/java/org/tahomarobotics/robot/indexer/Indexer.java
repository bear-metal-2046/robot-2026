package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

import org.tahomarobotics.robot.shooter.ShooterConstants;

public class Indexer {
    private final IndexerSubsystem indexer;

    private final Trigger indexerOffTrigger;
    private boolean indexerOff = true;
    //private final Trigger percentageControlEnabled;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOffTrigger = new Trigger(()-> indexerOff);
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
        return indexer.runOnce(()->
        {
            indexer.setAngularVelocity(INDEX_SPEED);
            // indexer.setAngularVelocity(
            //     RotationsPerSecond.of(SmartDashboard.getNumber(ShooterConstants.SHOOTER_RPS_DASHBOARD_KEY, 0))
            //         .times(ShooterConstants.SHOOTER_WHEEL_RADIUS.div(IndexerConstants.INDEXER_WHEEL_RADIUS)));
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

    //sysid
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return indexer.indexerSysid.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return indexer.indexerSysid.dynamic(direction);
    }

    //public Trigger percentageControlEnabled() {
    //    return percentageControlEnabled;
    //}
}
