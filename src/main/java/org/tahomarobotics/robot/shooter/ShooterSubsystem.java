package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class ShooterSubsystem extends AbstractSubsystem {

    private final StatusSignal<AngularVelocity> rightVelocity;
    private final StatusSignal<Current> rightCurrent;
    private final StatusSignal<Voltage> rightVoltage;

    static SysIdRoutine sysIdRoutine;

    private final VoltageOut voltageOut = new VoltageOut(0.0);



    private final StatusSignal<AngularVelocity> leftVelocity;
    private final StatusSignal<Current> leftCurrent;
    private final StatusSignal<Voltage> leftVoltage;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private final TalonFX rightShooterMotor = new TalonFX(RobotMap.RIGHT_SHOOTER_MOTOR_ID);
    private final TalonFX leftShooterMotor= new TalonFX(RobotMap.LEFT_SHOOTER_MOTOR_ID);


    ShooterSubsystem() {
        SmartDashboard.putNumber(SHOOTER_RPS_DASHBOARD_KEY, FIRING_VELOCITY.in(RotationsPerSecond));

        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("Right Shooter motor", rightShooterMotor, createShooterMotorConfig);

        leftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));

//        SmartDashboard.putNumber("shooter kP", 0);
//        SmartDashboard.putNumber("shooter kI", 0);
//        SmartDashboard.putNumber("shooter kD", 0);
//        SmartDashboard.putNumber("shooter kS", 0);
//        SmartDashboard.putNumber("shooter kV", 0);
//        SmartDashboard.putNumber("shooter kA", 0);
//        //fyi, putting a command into SmartDashboard turns it into a button
//        //that runs said command
//        SmartDashboard.putData("apply shooter PID", Commands.runOnce(() -> {
//            org.tinylog.Logger.info("Applying shooter PID...");
//            Slot0Configs shooterSlotConfig = new Slot0Configs();
//
//            shooterSlotConfig.kP = SmartDashboard.getNumber("shooter kP", 0);
//            shooterSlotConfig.kI = SmartDashboard.getNumber("shooter kI", 0);
//            shooterSlotConfig.kD = SmartDashboard.getNumber("shooter kD", 0);
//            shooterSlotConfig.kS = SmartDashboard.getNumber("shooter kS", 0);
//            shooterSlotConfig.kV = SmartDashboard.getNumber("shooter kV", 0);
//            shooterSlotConfig.kA = SmartDashboard.getNumber("shooter kA", 0);
//
//            rightShooterMotor.getConfigurator().apply(shooterSlotConfig);
//
//            sysIdRoutine = new SysIdRoutine(
//                    new SysIdRoutine.Config(
//                            Volts.of(1).per(Second),
//                            Volts.of(4),
//                            null,
//                            state -> SignalLogger.writeString("State", state.toString())
//                    ),
//                    new SysIdRoutine.Mechanism(
//                            (volts) -> leftShooterMotor.setControl(voltageOut.withOutput(volts)),
//                            null,
//                            this)
//
//            );
//        }));

        // right motor status signals
        rightVelocity = rightShooterMotor.getVelocity();
        rightCurrent = rightShooterMotor.getSupplyCurrent();
        rightVoltage = rightShooterMotor.getMotorVoltage();


        // left motor status signals

        leftVelocity = rightShooterMotor.getVelocity();
        leftCurrent = rightShooterMotor.getSupplyCurrent();
        leftVoltage = rightShooterMotor.getMotorVoltage();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                250,

                rightVelocity,
                rightVoltage,
                rightCurrent,

                leftVelocity,
                leftVoltage,
                leftCurrent,

                rightShooterMotor.getPosition(),
                leftShooterMotor.getPosition()
        );
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Shooter/Requested Velocity", angularVelocity.in(RotationsPerSecond));
        rightShooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        Logger.recordOutput("Shooter/Requested Velocity", RotationsPerSecond.of(0));
        rightShooterMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(rightCurrent, rightVoltage, rightVelocity,
                leftCurrent, leftVoltage, leftVelocity,
                rightShooterMotor.getPosition(),
                leftShooterMotor.getPosition()
        );
        Logger.recordOutput("Shooter/Right Motor/Velocity", rightVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Right Motor/Current", rightCurrent.getValue());
        Logger.recordOutput("Shooter/Right Motor/Voltage", rightVoltage.getValue());

        Logger.recordOutput("Shooter/Left Motor/Velocity", leftVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Left Motor/Current", leftCurrent.getValue());
        Logger.recordOutput("Shooter/Left Motor/Voltage", leftVoltage.getValue());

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
                            (volts) -> rightShooterMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                            null,
                            this
                    )
            );
}