package org.tahomarobotics.robot.hopper;

import static edu.wpi.first.units.Units.Volts;

import org.tahomarobotics.robot.hopper.HopperSubsystem.HopperState;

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

        indexingTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.INDEXING));
        ejectingTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.EJECTING));
        disabledTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.DISABLED));
    }

    public Command index() {
        return hopper.runOnce(() -> hopper.setState(HopperState.INDEXING));
    }

    public Command eject() {
        return hopper.runOnce(() -> hopper.setState(HopperState.EJECTING));
    }

    public Command disable() {
        return hopper.runOnce(() -> hopper.setState(HopperState.DISABLED));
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