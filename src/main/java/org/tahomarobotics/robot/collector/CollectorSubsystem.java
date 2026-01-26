package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;
import org.tahomarobotics.robot.util.SysIDChooser;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_MOTOR_ID;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX collectorMotor;
    private final VoltageOut voltageOut;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private static final VoltageOut voltControl = new VoltageOut(0);


    static SysIdRoutine sysIdRoutine;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    CollectorSubsystem() {
        collectorMotor = new TalonFX(COLLECTOR_MOTOR_ID);
        voltageOut = new VoltageOut(0.0);

        SmartDashboard.putNumber(COLLECTOR_ANGULAR_VELOCITY_DASHBOARD_KEY, SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond));

        SysIDChooser.register("Collector Rollers", sysIdRoutine);

        RobustConfigurator.tryConfigureTalonFX("collectorMotor",collectorMotor,CollectorConstants.COLLECTOR_MOTOR_CONFIG);

        SmartDashboard.putNumber("collector kP", 0);
        SmartDashboard.putNumber("collector kI", 0);
        SmartDashboard.putNumber("collector kD", 0);
        SmartDashboard.putNumber("collector kS", 0);
        SmartDashboard.putNumber("collector kV", 0);
        SmartDashboard.putNumber("collector kA", 0);
        //fyi, putting a command into SmartDashboard turns it into a button
        //that runs said command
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

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> collectorMotor.setControl(voltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)

        );
    }


    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("collector/Requested Velocity", angularVelocity);
        collectorMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        collectorMotor.stopMotor();
    }

    public static SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    ControlRequest getControlRequest() {
        return collectorMotor.getAppliedControl();
    }

    public void setPercentageOutput(double percentageOutput) {
        collectorMotor.setControl(voltControl.withOutput(percentageOutput * SmartDashboard.getNumber("Collector Maximum Voltage (0v-12v)", 6)));
    }


    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("collector/Velocity", velocitySignal.getValue());
        Logger.recordOutput("collector/Voltage", voltageSignal.getValue());
        Logger.recordOutput("collector/Current", currentSignal.getValue());
    }


}