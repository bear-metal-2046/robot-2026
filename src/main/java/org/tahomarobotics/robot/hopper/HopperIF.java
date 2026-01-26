package org.tahomarobotics.robot.hopper;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface HopperIF {
    default Command index() {
        return Commands.none();
    }

    default Command eject() {
        return Commands.none();
    }

    default Command disable() {
        return Commands.none();
    }

    default Trigger isIndexing() {
        return new Trigger(() -> false);
    }

    default Trigger isEjecting() {
        return new Trigger(() -> false);
    }

    default Trigger isDisabled() {
        return new Trigger(() -> false);
    }

    default void removeDefaultCommand() {}
}