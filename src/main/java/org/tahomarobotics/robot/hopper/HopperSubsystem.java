package org.tahomarobotics.robot.hopper;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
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
import static org.tahomarobotics.robot.RobotMap.HOPPER_MOTOR_ID;

public class HopperSubsystem extends AbstractSubsystem {
    private final TalonFX hopperMotor = new TalonFX(HOPPER_MOTOR_ID);
    private final VoltageOut voltageOut = new VoltageOut(0.0);

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private HopperState currentState = HopperState.DISABLED;

    HopperSubsystem() {
        SysIDChooser.register("Hopper Rollers", hopperSysID);

        RobustConfigurator.tryConfigureTalonFX("Hopper Motor", hopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);

        voltageSignal = hopperMotor.getMotorVoltage();
        velocitySignal = hopperMotor.getVelocity();
        currentSignal = hopperMotor.getSupplyCurrent();
    }

    void setState(HopperState state) {
        currentState = state;
        hopperMotor.setControl(state.getControlRequest());

        // Log the requested velocity
        if (state.getControlRequest() instanceof MotionMagicVelocityVoltage) {
            Logger.recordOutput("Hopper/Requested Velocity",
                    ((MotionMagicVelocityVoltage) state.getControlRequest()).getVelocityMeasure().in(RotationsPerSecond));
        } else {
            // Assumes NeutralOut if the ControlRequest is not MotionMagicVelocityVoltage
            Logger.recordOutput("Hopper/Requested Velocity", 0.0);
        }
    }

    Voltage getAppliedVoltage() {
        return voltageSignal.getValue();
    }

    private final SysIdRoutine hopperSysID = new SysIdRoutine(
            new SysIdRoutine.Config(
                    Volts.of(1).per(Second),
                    Volts.of(4),
                    null,
                    state -> SignalLogger.writeString("State", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                    (volts) -> hopperMotor.setControl(voltageOut.withOutput(volts)),
                    null,
                    this)
    );

    public HopperState getCurrentState() {
        return currentState;
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Hopper/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Hopper/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Hopper/Current", currentSignal.getValue());

        Logger.recordOutput("Hopper/State", currentState.name());
    }

    enum HopperState {
        INDEXING(new MotionMagicVelocityVoltage(HopperConstants.INDEXING_VELOCITY)),
        EJECTING(new MotionMagicVelocityVoltage(HopperConstants.EJECTING_VELOCITY)),
        DISABLED(new NeutralOut());

        HopperState(ControlRequest controlRequest) {
            this.controlRequest = controlRequest;
        }

        private final ControlRequest controlRequest;

        public ControlRequest getControlRequest() {
            return controlRequest;
        }
    }
}