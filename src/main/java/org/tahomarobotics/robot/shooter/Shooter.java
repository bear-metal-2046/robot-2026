package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import java.util.function.DoubleSupplier;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class Shooter implements AutoCloseable{

    private final ShooterSubsystem shooter;
    private boolean shooterOff = true;
    private final Trigger shooterOffTrigger;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
        shooterOffTrigger = new Trigger(() -> shooterOff);
    }

    public Command turnOn(){
        return shooter.runOnce(()->
        {
            shooterOff = false;
            shooter.setAngularVelocity(RotationsPerSecond.of(SmartDashboard.getNumber(SHOOTER_RPS_DASHBOARD_KEY, 0)));
        });
    }

    public Command turnOff(){
        return shooter.runOnce(() -> {
            shooterOff = true;
            shooter.stopMotor();
        });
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
        return shooterOffTrigger;
    }
    //sysid
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return shooter.shooterSysid.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return shooter.shooterSysid.dynamic(direction);
    }

    public void close() {

    }
}
