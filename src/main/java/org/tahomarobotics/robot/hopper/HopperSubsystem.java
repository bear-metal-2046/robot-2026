package org.tahomarobotics.robot.hopper;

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
import static org.tahomarobotics.robot.RobotMap.HOPPER_MOTOR_ID;

public class HopperSubsystem extends AbstractSubsystem {
    private final TalonFX hopperMotor = new TalonFX(HOPPER_MOTOR_ID);
    private final VoltageOut voltageOut = new VoltageOut(0.0);

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    HopperSubsystem() {
        SysIDChooser.register("Hopper Rollers", hopperSysID);

        RobustConfigurator.tryConfigureTalonFX("hopperMotor", hopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);

        voltageSignal = hopperMotor.getMotorVoltage();
        velocitySignal = hopperMotor.getVelocity();
        currentSignal = hopperMotor.getSupplyCurrent();
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Hopper/Requested Velocity", angularVelocity);
        hopperMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        hopperMotor.stopMotor();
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

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Hopper/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Hopper/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Hopper/Current", currentSignal.getValue());
    }
}