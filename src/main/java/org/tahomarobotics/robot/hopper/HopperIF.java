package org.tahomarobotics.robot.hopper;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface HopperIF {
    default Command sysIdQuasistaticForward() {
        return Commands.none();
    }

    default Command sysIdQuasistaticReverse() {
        return Commands.none();
    }

    default Command sysIdDynamicForward() {
        return Commands.none();
    }

    default Command sysIdDynamicReverse() {
        return Commands.none();
    }
    
    default Command turnOn() {
        return Commands.none();
    }

    default Command turnOff() {
        return Commands.none();
    }

    default Trigger isOff() {
        // Stubbed Trigger: returns false by default to match Commands.none() stubs above.
        return new Trigger(() -> false);
    }
}