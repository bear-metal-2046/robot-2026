package org.tahomarobotics.robot.hopper;

import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class Hopper implements HopperIF {
    private final HopperSubsystem hopper;
    private final Trigger indexingTrigger;
    private final Trigger ejectingTrigger;
    private final Trigger disabledTrigger;

    public Hopper() {
        this(new HopperSubsystem());
    }

    public Hopper(HopperSubsystem hopperSubsystem) {
        this.hopper = hopperSubsystem;

        indexingTrigger = new Trigger(() -> hopper.getAppliedVoltage().gt(Volts.of(0)));
        ejectingTrigger = new Trigger(() -> hopper.getAppliedVoltage().lt(Volts.of(0)));
        disabledTrigger = new Trigger(() -> hopper.getAppliedVoltage().isEquivalent(Volts.of(0)));
    }

    public Command index() {
        return hopper.runOnce(() -> hopper.setAngularVelocity(HopperConstants.INDEXING_VELOCITY));
    }

    public Command eject() {
        return hopper.runOnce(() -> hopper.setAngularVelocity(HopperConstants.EJECTING_VELOCITY));
    }

    public Command disable() {
        return hopper.runOnce(() -> hopper.stopMotor());
    }

    public Trigger isIndexing() {
        return indexingTrigger;
    }

    public Trigger isEjecting() {
        return ejectingTrigger;
    }

    public Trigger isDisabled() {
        return disabledTrigger;
    }

    public void removeDefaultCommand() {
        hopper.removeDefaultCommand();
    }
}