package org.tahomarobotics.robot.collector;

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
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_MOTOR_ID;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX collectorMotor;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    CollectorSubsystem() {
        collectorMotor = new TalonFX(COLLECTOR_MOTOR_ID);
        SmartDashboard.putNumber(COLLECTOR_ANGULAR_VELOCITY_DASHBOARD_KEY, SET_ANGULAR_VELOCITY_DEFAULT.in(RadiansPerSecond));


        RobustConfigurator.tryConfigureTalonFX("collectorMotor",collectorMotor,CollectorConstants.COLLECTOR_MOTOR_CONFIG);

        SmartDashboard.putNumber("collector kP", 0);
        SmartDashboard.putNumber("collector kI", 0);
        SmartDashboard.putNumber("collector kD", 0);
        SmartDashboard.putNumber("collector kS", 0);
        SmartDashboard.putNumber("collector kV", 0);
        SmartDashboard.putNumber("collector kA", 0);

        SmartDashboard.putData("apply collector pid", Commands.runOnce(() -> {
            org.tinylog.Logger.info("Applying collector PID...");
            Slot0Configs collectorSlotConfig = new Slot0Configs();

            collectorSlotConfig.kP = SmartDashboard.getNumber("Hopper kP", 0);
            collectorSlotConfig.kI = SmartDashboard.getNumber("Hopper kI", 0);
            collectorSlotConfig.kD = SmartDashboard.getNumber("Hopper kD", 0);
            collectorSlotConfig.kS = SmartDashboard.getNumber("Hopper kS", 0);
            collectorSlotConfig.kV = SmartDashboard.getNumber("Hopper kV", 0);
            collectorSlotConfig.kA = SmartDashboard.getNumber("Hopper kA", 0);

            collectorMotor.getConfigurator().apply(collectorSlotConfig);
        }));

        voltageSignal = collectorMotor.getMotorVoltage();
        velocitySignal = collectorMotor.getVelocity();
        currentSignal = collectorMotor.getSupplyCurrent();
    }


    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("collector/Requested Velocity", angularVelocity);
        collectorMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        collectorMotor.stopMotor();
    }

    ControlRequest getControlRequest() {
        return collectorMotor.getAppliedControl();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("collector/Velocity", velocitySignal.getValue());
        Logger.recordOutput("collector/Voltage", voltageSignal.getValue());
        Logger.recordOutput("collector/Current", currentSignal.getValue());
    }


}