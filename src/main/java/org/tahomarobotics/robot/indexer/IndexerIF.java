package org.tahomarobotics.robot.indexer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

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

    default Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return Commands.none();
    }

    default Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return Commands.none();
    }
}
