package org.tahomarobotics.robot.hopper;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.hopper.HopperConstants.HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY;
import static org.tahomarobotics.robot.hopper.HopperConstants.SET_ANGULAR_VELOCITY_DEFAULT;

public class Hopper {
    private final HopperSubsystem hopper;

    private final Trigger isOff;

    public Hopper() {
        this(new HopperSubsystem());
    }

    public Hopper(HopperSubsystem hopperSubsystem) {
        this.hopper = hopperSubsystem;

        isOff = new Trigger(() -> !(hopper.getControlRequest() instanceof NeutralOut));
    }


    public Command turnOn(){
        return hopper.runOnce(()->hopper.setAngularVelocity(
                RotationsPerSecond.of(SmartDashboard.getNumber(
                        HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY,SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond)))));

    }

    public Command turnOff(){
        return hopper.runOnce(hopper::stopMotor);
    }

    public Trigger isOff() {
        return isOff;
    }

}