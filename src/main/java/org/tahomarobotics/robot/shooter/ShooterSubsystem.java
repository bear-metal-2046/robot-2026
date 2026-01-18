package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class ShooterSubsystem extends AbstractSubsystem {
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;
    private final StatusSignal<Voltage> voltageSignal;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private final TalonFX shooterMotor = new TalonFX(RobotMap.SHOOTER_MOTOR_ID);

    ShooterSubsystem() {
        SmartDashboard.putNumber(SHOOTER_RPS_DASHBOARD_KEY, FIRING_VELOCITY.in(RotationsPerSecond));

        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("Shooter motor", shooterMotor, createShooterMotorConfig);

        // Assign status signals
        velocitySignal = shooterMotor.getVelocity();
        currentSignal = shooterMotor.getSupplyCurrent();
        voltageSignal = shooterMotor.getMotorVoltage();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution 
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                250,
                velocitySignal,
                voltageSignal,
                currentSignal,
                shooterMotor.getPosition());
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Shooter/Requested Velocity", angularVelocity.in(RotationsPerSecond));
        shooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        Logger.recordOutput("Shooter/Requested Velocity", RotationsPerSecond.of(0));
        shooterMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Shooter/Velocity", velocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Current", currentSignal.getValue());
        Logger.recordOutput("Shooter/Voltage", voltageSignal.getValue());
    }

    public final SysIdRoutine shooterSysid =
        new SysIdRoutine(
                new SysIdRoutine.Config(
                    null,         // Use default ramp rate (1 V/s)
                    Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                    null,          // Use default timeout (10 s)
                    // Log state with Phoenix SignalLogger class
                    (state) -> SignalLogger.writeString("state", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                    (volts) -> shooterMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                    null,
                    this
                )
        );
}
