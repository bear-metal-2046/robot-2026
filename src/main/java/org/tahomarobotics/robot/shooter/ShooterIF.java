package org.tahomarobotics.robot.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface ShooterIF {
    default Command turnOn() {
        return Commands.none();
    }

    default Command turnOff() {
        return Commands.none();
    }

    default void setDefaultCommand(Command defaultCommand) {
        // No-op stub.
    }

    default Trigger isOff() {
        return new Trigger(() -> false);
    }

    default void removeDefaultCommand() {}
}
