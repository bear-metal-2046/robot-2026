package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;
import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

public class IndexerSubsystem extends AbstractSubsystem {
    private final TalonFX indexerMotor;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private Voltage voltageRequest = SET_VOLTAGE_DEFAULT;
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    IndexerSubsystem() {
        indexerMotor = new TalonFX(INDEXER_MOTOR_ID);
        SmartDashboard.putNumber(INDEXER_VOLTAGE_DASHBOARD_KEY, SET_VOLTAGE_DEFAULT.in(Volts));
        SmartDashboard.putNumber(INDEXER_RPM_DASHBOARD_KEY, SET_RPM_DEFAULT.in(RPM));
        SmartDashboard.putBoolean(INDEXER_RPM_TOGGLE_KEY, true);
        //SmartDashboard.putBoolean(INDEXER_PERCENT_TOGGLE_KEY,false);


        RobustConfigurator.tryConfigureTalonFX("IndexerMotor",indexerMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);

        SmartDashboard.putNumber("Indexer kP", 0);
        SmartDashboard.putNumber("Indexer kI", 0);
        SmartDashboard.putNumber("Indexer kD", 0);
        SmartDashboard.putNumber("Indexer kS", 0);
        SmartDashboard.putNumber("Indexer kV", 0);
        SmartDashboard.putNumber("Indexer kA", 0);

        SmartDashboard.putData("apply shooter pid", Commands.runOnce(() -> {
            org.tinylog.Logger.info("Applying shooter PID...");
            Slot0Configs indexerSlotConfig = new Slot0Configs();

            indexerSlotConfig.kP = SmartDashboard.getNumber("Shooter kP", 1);
            indexerSlotConfig.kI = SmartDashboard.getNumber("Shooter kI", 0);
            indexerSlotConfig.kD = SmartDashboard.getNumber("Shooter kD", 0);
            indexerSlotConfig.kS = SmartDashboard.getNumber("Shooter kS", 0);
            indexerSlotConfig.kV = SmartDashboard.getNumber("Shooter kV", 0);
            indexerSlotConfig.kA = SmartDashboard.getNumber("Shooter kA", 0);

            indexerMotor.getConfigurator().apply(indexerSlotConfig);
        }));

        voltageSignal = indexerMotor.getMotorVoltage();
        velocitySignal = indexerMotor.getVelocity();
        currentSignal = indexerMotor.getSupplyCurrent();
    }

    void setVoltage(Voltage voltage) {
        voltageRequest = voltage;
        indexerMotor.setVoltage(voltageRequest.in(Volts));
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Indexer/Requested Velocity", angularVelocity);
        indexerMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        indexerMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Indexer/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Indexer/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Indexer/Current", currentSignal.getValue());
    }


}
