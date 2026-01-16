package org.tahomarobotics.robot.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import java.util.function.DoubleSupplier;


public class Shooter implements AutoCloseable{
    private final ShooterSubsystem shooter;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
    }

    public Command percentageControl (DoubleSupplier percentageInput) {
        return Commands.run(() -> {
            shooter.setPercentControl(percentageInput.getAsDouble());
        });
    }

    public void setDefaultCommand (Command defaultCommand) {
        shooter.setDefaultCommand(defaultCommand);
    }

    public void close() {

    }
}
