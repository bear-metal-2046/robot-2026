package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_VOLTAGE_DASHBOARD_KEY;
import static org.tahomarobotics.robot.indexer.IndexerConstants.SET_VOLTAGE_DEFAULT;

public class IndexerSubsystem implements Subsystem {
    private final TalonFX indexerMotor;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;

    private Voltage voltageRequest = SET_VOLTAGE_DEFAULT;
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    IndexerSubsystem() {
        indexerMotor = new TalonFX(INDEXER_MOTOR_ID);
        SmartDashboard.putNumber(INDEXER_VOLTAGE_DASHBOARD_KEY,SET_VOLTAGE_DEFAULT.in(Volts));

        RobustConfigurator.tryConfigureTalonFX("IndexerMotor",indexerMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);

        voltageSignal = indexerMotor.getMotorVoltage();
        velocitySignal = indexerMotor.getVelocity();
    }

    void setVoltage(Voltage voltage) {
        voltageRequest = voltage;
        indexerMotor.setVoltage(voltageRequest.in(Volts));
    }

    void stopMotor() {
        indexerMotor.stopMotor();
    }

    ControlRequest getMotorControlRequest() {
        return indexerMotor.getAppliedControl();
    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal);
        Logger.recordOutput("Indexer/Velocity", velocitySignal.getValueAsDouble());
        Logger.recordOutput("Indexer/Voltage", voltageSignal.getValueAsDouble());
    }


}
