package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import java.util.function.DoubleSupplier;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class Collector {
    private final CollectorSubsystem collector;

    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;
    }


    public Command turnOn(){
        return collector.runOnce(()->collector.setAngularVelocity(
                RotationsPerSecond.of(SmartDashboard.getNumber(
                        COLLECTOR_ANGULAR_VELOCITY_DASHBOARD_KEY,SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond)))));

    }

    public Command sysIdQuasistaticForward() {
        return CollectorSubsystem.getSysIdRoutine().quasistatic(SysIdRoutine.Direction.kForward);
    }

    public Command sysIdQuasistaticReverse() {
        return CollectorSubsystem.getSysIdRoutine().quasistatic(SysIdRoutine.Direction.kReverse);
    }

    public Command sysIdDynamicForward() {
        return CollectorSubsystem.getSysIdRoutine().dynamic(SysIdRoutine.Direction.kForward);
    }

    public Command sysIdDynamicReverse() {
        return CollectorSubsystem.getSysIdRoutine().dynamic(SysIdRoutine.Direction.kReverse);
    }

    Command signalLoggerStart() {
        return Commands.runOnce(SignalLogger::start);
    }

    Command signalLoggerStop() {
        return Commands.runOnce(SignalLogger::stop);
    }

    public Command turnOff(){
        return collector.runOnce(collector::stopMotor);
    }

    public Command dynamicPercentageControl(DoubleSupplier speedPercentage) {
        return collector.run(() -> collector.setAngularVelocity(MAX_ANGULAR_VELOCITY.times(speedPercentage.getAsDouble())));
    }

    public void setDefaultCommand(Command defaultCommand) {
        collector.setDefaultCommand(defaultCommand);
    }

}