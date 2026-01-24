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

    static SysIdRoutine sysIdRoutine;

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
        SmartDashboard.putNumber("indexer kP", 0);
        SmartDashboard.putNumber("indexer kI", 0);
        SmartDashboard.putNumber("indexer kD", 0);
        SmartDashboard.putNumber("indexer kS", 0);
        SmartDashboard.putNumber("indexer kV", 0);
        SmartDashboard.putNumber("indexer kA", 0);
        //fyi, putting a command into SmartDashboard turns it into a button
        //that runs said command
        SmartDashboard.putData("apply indexer PID", Commands.runOnce(() -> {
            org.tinylog.Logger.info("Applying indexer PID...");
            Slot0Configs IndexerSlotConfig = new Slot0Configs();

            IndexerSlotConfig.kP = SmartDashboard.getNumber("indexer kP", 0);
            IndexerSlotConfig.kI = SmartDashboard.getNumber("indexer kI", 0);
            IndexerSlotConfig.kD = SmartDashboard.getNumber("indexer kD", 0);
            IndexerSlotConfig.kS = SmartDashboard.getNumber("indexer kS", 0);
            IndexerSlotConfig.kV = SmartDashboard.getNumber("indexer kV", 0);
            IndexerSlotConfig.kA = SmartDashboard.getNumber("indexer kA", 0);

            indexerMotor.getConfigurator().apply(IndexerSlotConfig);

            sysIdRoutine = new SysIdRoutine(
                    new SysIdRoutine.Config(
                            Volts.of(1).per(Second),
                            Volts.of(4),
                            null,
                            state -> SignalLogger.writeString("State", state.toString())
                    ),
                    new SysIdRoutine.Mechanism(
                            (volts) -> indexerMotor.setControl(voltageOut.withOutput(volts)),
                            null,
                            this)

            );
        }));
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
