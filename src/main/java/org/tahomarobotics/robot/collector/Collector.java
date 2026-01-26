package org.tahomarobotics.robot.collector;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class Collector implements CollectorIF {
    private final CollectorSubsystem collector;

    private final Trigger isCollecting;
    private final Trigger isEjecting;
    private final Trigger isIdle;

    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;

        isCollecting = new Trigger(()-> collector.getCurrentRollerState().equals(RollerState.COLLECTING));
        isEjecting = new Trigger(()-> collector.getCurrentRollerState().equals(RollerState.EJECTING));
        isIdle = new Trigger(()-> collector.getCurrentRollerState().equals(RollerState.IDLE));
    }

    public Command collect(){
        return collector.runOnce(()->collector.setRollerAngularVelocity(COLLECTING_SPEED));
    }

    public Command eject(){
        return collector.runOnce(()->collector.setRollerAngularVelocity(EJECTING_SPEED));
    }

    public Command disableRollers(){
        return collector.runOnce(collector::stopRollerMotor);
    }

    public void setDefaultCommand(Command defaultCommand) {
        collector.setDefaultCommand(defaultCommand);
    }

    public void removeDefaultCommand() {
        collector.removeDefaultCommand();
    }

    public Trigger getIsCollecting() {
        return isCollecting;
    }

    public Trigger getIsEjecting() {
        return isEjecting;
    }

    public Trigger getIsIdle() {
        return isIdle;
    }
}