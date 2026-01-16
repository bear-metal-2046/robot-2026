package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.chassis.ChassisConstants;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class ShooterSubsystem extends AbstractSubsystem {
    private static final VoltageOut voltOut = new VoltageOut(0d);
    private static final TalonFX shooterMotor = new TalonFX(RobotMap.SHOOTER_MOTOR);

    ShooterSubsystem() {
        SmartDashboard.putNumber("Shooter max voltage (0-12v)", 4d);
        RobustConfigurator.tryConfigureTalonFX("Shooter motor", shooterMotor, createShooterMotorConfig);
    }
    @Override
    public void subsystemPeriodic() {
    }

    public void
    setPercentControl(double setPercentage) {
        shooterMotor.setControl(voltOut.withOutput(setPercentage * SmartDashboard.getNumber("Shooter max voltage (0-12v)" , 0d)));
    }

}
