package org.tahomarobotics.robot.indexer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface IndexerIF {
    default Command turnOn() {
        return Commands.none();
    }

    default Command turnOff() {
        return Commands.none();
    }

    default Trigger isOff() {
        return new Trigger(() -> false);
    }

    default Command setIndexerSpeed(java.util.function.DoubleSupplier speed) {
        return Commands.none();
    }

    default Command setIndexerSpeed(double speed) {
        return Commands.none();
    }

    default void removeDefaultCommand() {}
}
