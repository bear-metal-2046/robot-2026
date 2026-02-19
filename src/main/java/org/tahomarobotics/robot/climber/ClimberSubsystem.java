package org.tahomarobotics.robot.climber;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static org.tahomarobotics.robot.climber.ClimberConstants.*;

public class ClimberSubsystem extends AbstractSubsystem {
    // -- Motors --
    private final TalonFX climberMotor = new TalonFX(RobotMap.CLIMBER_MOTOR_ID);

    // -- Status signals --
    private final StatusSignal<Angle> climberPosition;
    private final StatusSignal<AngularVelocity> climberVelocity;
    private final StatusSignal<Voltage> climberVoltage;
    private final StatusSignal<Current> climberCurrent;

    ClimberSubsystem() {
        // Configure climber motor
        RobustConfigurator.tryConfigureTalonFX("Climber Motor", climberMotor, CLIMBER_MOTOR_CONFIG);

        // Bind status signals
        climberPosition = climberMotor.getPosition();
        climberVelocity = climberMotor.getVelocity();
        climberVoltage = climberMotor.getMotorVoltage();
        climberCurrent = climberMotor.getSupplyCurrent();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(climberPosition, climberVelocity, climberVoltage, climberCurrent);

        Logger.recordOutput("Climber/Climber Motor/Position", climberPosition.getValue().in(Degrees));
        Logger.recordOutput("Climber/Climber Motor/Velocity", climberVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Climber/Climber Motor/Voltage", climberVoltage.getValue());
        Logger.recordOutput("Climber/Climber Motor/Current", climberCurrent.getValue());
    }
}
