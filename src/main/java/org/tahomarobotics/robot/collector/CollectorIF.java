package org.tahomarobotics.robot.collector;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;

public interface CollectorIF {
    default Command turnOn(){
        return Commands.none();
    }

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

    default Command turnOff(){
        return Commands.none();
    }

    default Command dynamicVelocityControl(DoubleSupplier speedPercentage) {
        return Commands.none();
    }

    default void setDefaultCommand(Command defaultCommand) {}
}