package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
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
    private RollerState currentState = RollerState.IDLE;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;




    static SysIdRoutine sysIdRoutine;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    CollectorSubsystem() {
        collectorMotor = new TalonFX(COLLECTOR_MOTOR_ID);
        voltageOut = new VoltageOut(0.0);

        RobustConfigurator.tryConfigureTalonFX("collectorMotor",collectorMotor,CollectorConstants.COLLECTOR_MOTOR_CONFIG);

        voltageSignal = collectorMotor.getMotorVoltage();
        velocitySignal = collectorMotor.getVelocity();
        currentSignal = collectorMotor.getSupplyCurrent();

        SysIDChooser.register("Collector Rollers", sysIdRoutine);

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
        //positive velocities set the state to collecting, negative set it to ejecting
        currentState = (angularVelocity.in(RotationsPerSecond) > 0) ? RollerState.COLLECTING : RollerState.EJECTING;
        Logger.recordOutput("Collector/Requested Velocity", angularVelocity);
        collectorMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        currentState = RollerState.IDLE;
        collectorMotor.stopMotor();
    }

    ControlRequest getControlRequest() {
        return collectorMotor.getAppliedControl();
    }

    RollerState getCurrentState() {
        return currentState;
    }


    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Collector/State", currentState);
        Logger.recordOutput("Collector/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Collector/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Collector/Current", currentSignal.getValue());
    }


}