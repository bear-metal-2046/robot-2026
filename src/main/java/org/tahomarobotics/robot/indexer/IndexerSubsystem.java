package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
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

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;

public class IndexerSubsystem extends AbstractSubsystem {
    private final TalonFX indexerMotor = new TalonFX(INDEXER_MOTOR_ID);

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private final VoltageOut voltageOut = new VoltageOut(0.0);

    IndexerSubsystem() {
        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("IndexerMotor",indexerMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);

        // Assign status signals
        voltageSignal = indexerMotor.getMotorVoltage();
        velocitySignal = indexerMotor.getVelocity();
        currentSignal = indexerMotor.getSupplyCurrent();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution 
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                250,
                voltageSignal,
                velocitySignal,
                currentSignal,
                indexerMotor.getPosition());
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Indexer/Requested Velocity", angularVelocity.in(RotationsPerSecond));
        indexerMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        Logger.recordOutput("Indexer/Requested Velocity", RotationsPerSecond.of(0));
        indexerMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Indexer/Velocity", velocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Indexer/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Indexer/Current", currentSignal.getValue());
    }

    public final SysIdRoutine indexerSysid =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,        // Use default ramp ratLogger.addDataReceiver(new NT4Publisher());e (1 V/s)
                Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                null,        // Use default timeout (10 s)
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) -> indexerMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                null,
                this
            )
        );
}
