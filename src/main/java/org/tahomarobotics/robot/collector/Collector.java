package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class Collector {
    private final CollectorSubsystem collector;

    private final Trigger isOff;

    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;

        isOff = new Trigger(() -> !(collector.getControlRequest() instanceof NeutralOut));
    }


    public Command turnOn(){
        return collector.runOnce(()->collector.setAngularVelocity(
                RotationsPerSecond.of(SmartDashboard.getNumber(
                        COLLECTOR_ANGULAR_VELOCITY_DASHBOARD_KEY,SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond)))));

    }

    public Command turnOff(){
        return collector.runOnce(collector::stopMotor);
    }

    public Trigger isOff() {
        return isOff;
    }

}