package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DigitalInput;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.BooleanSupplier;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class ShooterSubsystem extends AbstractSubsystem implements AutoCloseable {

    private final TalonFX shooterMotor;


    public ShooterSubsystem() {
        shooterMotor = new TalonFX(RobotMap.SHOOTER_MOTOR_ID); // add real motor ID

        RobustConfigurator.tryConfigureTalonFX("Shooter Motor", shooterMotor, createShooterMotorConfig);

        Logger.recordOutput("Shooter ", "Creating an instance of ShooterSubsystem...");

    }





    public TalonFX getShooterMotor() {

        return shooterMotor;
    }

    @Override
    public void subsystemPeriodic() {

        Logger.recordOutput("Shooter/Velocity", shooterMotor.getVelocity().getValue());
        Logger.recordOutput("Shooter/Stator Current", shooterMotor.getStatorCurrent().getValue());
        Logger.recordOutput("Shooter/Supply Voltage", shooterMotor.getSupplyVoltage().getValue());
    }

    @Override
    public void close()  {
        shooterMotor.close();
    }




}
