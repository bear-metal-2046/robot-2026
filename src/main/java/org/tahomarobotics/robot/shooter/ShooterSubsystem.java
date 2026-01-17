package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.chassis.ChassisConstants;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Function;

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
        //SmartDashboard.putNumber(SHOOTER_VOLTAGE_DASHBOARD_KEY, 4d);
        SmartDashboard.putNumber(SHOOTER_RPS_DASHBOARD_KEY, FIRING_VELOCITY.in(RotationsPerSecond));
        RobustConfigurator.tryConfigureTalonFX("Shooter motor", shooterMotor, createShooterMotorConfig);

        // SmartDashboard.putNumber("Shooter kP", 0);
        // SmartDashboard.putNumber("Shooter kI", 0);
        // SmartDashboard.putNumber("Shooter kD", 0);
        // SmartDashboard.putNumber("Shooter kS", 0);
        // SmartDashboard.putNumber("Shooter kV", 0);
        // SmartDashboard.putNumber("Shooter kA", 0);

        // SmartDashboard.putData("apply shooter pid", Commands.runOnce(() -> {
        //     org.tinylog.Logger.info("Applying shooter PID...");
        //     Slot0Configs shooterSlotConfig = new Slot0Configs();

        //     shooterSlotConfig.kP = SmartDashboard.getNumber("Shooter kP", 1);
        //     shooterSlotConfig.kI = SmartDashboard.getNumber("Shooter kI", 0);
        //     shooterSlotConfig.kD = SmartDashboard.getNumber("Shooter kD", 0);
        //     shooterSlotConfig.kS = SmartDashboard.getNumber("Shooter kS", 0);
        //     shooterSlotConfig.kV = SmartDashboard.getNumber("Shooter kV", 0);
        //     shooterSlotConfig.kA = SmartDashboard.getNumber("Shooter kA", 0);

        //     shooterMotor.getConfigurator().apply(shooterSlotConfig);
        // }).ignoringDisable(true));

        velocitySignal = shooterMotor.getVelocity();
        currentSignal = shooterMotor.getSupplyCurrent();
        voltageSignal = shooterMotor.getMotorVoltage();


        BaseStatusSignal.setUpdateFrequencyForAll(
                250,
                shooterMotor.getVelocity(),
                shooterMotor.getPosition(),
                shooterMotor.getMotorVoltage());
    }



    //public void setPercentControl(double setPercentage) {
    //    shooterMotor.setControl(voltOut.withOutput(setPercentage * SmartDashboard.getNumber(SHOOTER_VOLTAGE_DASHBOARD_KEY , 0d)));
    //}

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Shooter/Requested Velocity", angularVelocity);
        Logger.recordOutput("Shooter/Requested Velocity Units", angularVelocity.unit().name());
        shooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        shooterMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Shooter/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Shooter/Velocity Units", velocitySignal.getValue().unit().name());
        Logger.recordOutput("Shooter/Current", currentSignal.getValue());
        Logger.recordOutput("Shooter/Voltage", voltageSignal.getValue());
    }

    public final SysIdRoutine shooterSysid =
            new SysIdRoutine(
                    new SysIdRoutine.Config(
                            null,        // Use default ramp ratLogger.addDataReceiver(new NT4Publisher());e (1 V/s)
                            Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                            null,        // Use default timeout (10 s)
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
