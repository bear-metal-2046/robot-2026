package org.tahomarobotics.robot.collector;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;

public interface CollectorIF {
    default Command collect(){
        return Commands.none();
    }

    default Command eject(){
        return Commands.none();
    }

    default Command disableRollers(){
        return Commands.none();
    }

    default void setDefaultCommand(Command defaultCommand) {}

    default void removeDefaultCommand() {}
}