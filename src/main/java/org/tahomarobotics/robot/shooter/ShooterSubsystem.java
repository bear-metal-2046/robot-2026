package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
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
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private static final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private static final TalonFX shooterMotor = new TalonFX(RobotMap.SHOOTER_MOTOR_ID);

    ShooterSubsystem() {
        //SmartDashboard.putNumber(SHOOTER_VOLTAGE_DASHBOARD_KEY, 4d);
        SmartDashboard.putNumber(SHOOTER_RPM_DASHBOARD_KEY, SET_RPM_DEFAULT.in(RPM));
        RobustConfigurator.tryConfigureTalonFX("Shooter motor", shooterMotor, createShooterMotorConfig);

        velocitySignal = shooterMotor.getVelocity();
        currentSignal = shooterMotor.getTorqueCurrent();

    }

    //public void setPercentControl(double setPercentage) {
    //    shooterMotor.setControl(voltOut.withOutput(setPercentage * SmartDashboard.getNumber(SHOOTER_VOLTAGE_DASHBOARD_KEY , 0d)));
    //}

    void setAngularVelocity(AngularVelocity angularVelocity) {
        shooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        shooterMotor.stopMotor();
    }

    ControlRequest getMotorControlRequest() {
        return shooterMotor.getAppliedControl();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(velocitySignal, currentSignal);
        Logger.recordOutput("Shooter/Velocity", velocitySignal.getValueAsDouble());
        Logger.recordOutput("Shooter/Current", currentSignal.getValueAsDouble());
    }
}
