package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.function.DoubleSupplier;

import static edu.wpi.first.units.Units.RPM;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;



public class Shooter implements AutoCloseable{

    private final ShooterSubsystem shooter;
    private final Trigger shooterOff;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
        shooterOff = new Trigger(()-> !(shooter.getMotorControlRequest() instanceof NeutralOut));
    }

    public Command turnOn(){
        return shooter.runOnce(()->shooter.setAngularVelocity(
                RPM.of(SmartDashboard.getNumber(SHOOTER_RPM_DASHBOARD_KEY, SET_RPM_DEFAULT.in(RPM)))));
    }

    public Command turnOff(){
        return shooter.runOnce(shooter::stopMotor);
    }

    //public Command percentageControl (DoubleSupplier percentageInput) {
    //    return shooter.run(() -> {
    //        shooter.setPercentControl(percentageInput.getAsDouble());
    //    });
    //}

    public void setDefaultCommand (Command defaultCommand) {
        shooter.setDefaultCommand(defaultCommand);
    }

    public Trigger isOff() {
        return shooterOff;
    }

    public void close() {

    }
}
