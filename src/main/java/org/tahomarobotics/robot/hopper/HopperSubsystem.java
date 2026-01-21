package org.tahomarobotics.robot.hopper;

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

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static org.tahomarobotics.robot.RobotMap.HOPPER_MOTOR_ID;
import static org.tahomarobotics.robot.hopper.HopperConstants.HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY;
import static org.tahomarobotics.robot.hopper.HopperConstants.SET_ANGULAR_VELOCITY_DEFAULT;

public class HopperSubsystem extends AbstractSubsystem {
    private final TalonFX hopperMotor;
    private final VoltageOut voltageOut;

    static SysIdRoutine sysIdRoutine;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    HopperSubsystem() {
        hopperMotor = new TalonFX(HOPPER_MOTOR_ID);
        voltageOut = new VoltageOut(0.0);

        SmartDashboard.putNumber(HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY, SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond));


        RobustConfigurator.tryConfigureTalonFX("hopperMotor", hopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);

        SmartDashboard.putNumber("hopper kP", 0);
        SmartDashboard.putNumber("hopper kI", 0);
        SmartDashboard.putNumber("hopper kD", 0);
        SmartDashboard.putNumber("hopper kS", 0);
        SmartDashboard.putNumber("hopper kV", 0);
        SmartDashboard.putNumber("hopper kA", 0);
        //fyi, putting a command into SmartDashboard turns it into a button
        //that runs said command
        SmartDashboard.putData("apply hopper pid", Commands.runOnce(() -> {
            org.tinylog.Logger.info("Applying hopper PID...");
            Slot0Configs hopperSlotConfig = new Slot0Configs();

            hopperSlotConfig.kP = SmartDashboard.getNumber("Hopper kP", 0);
            hopperSlotConfig.kI = SmartDashboard.getNumber("Hopper kI", 0);
            hopperSlotConfig.kD = SmartDashboard.getNumber("Hopper kD", 0);
            hopperSlotConfig.kS = SmartDashboard.getNumber("Hopper kS", 0);
            hopperSlotConfig.kV = SmartDashboard.getNumber("Hopper kV", 0);
            hopperSlotConfig.kA = SmartDashboard.getNumber("Hopper kA", 0);

            hopperMotor.getConfigurator().apply(hopperSlotConfig);
        }));

        voltageSignal = hopperMotor.getMotorVoltage();
        velocitySignal = hopperMotor.getVelocity();
        currentSignal = hopperMotor.getSupplyCurrent();


        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        null,
                        Volts.of(4),
                        //this 4 is what the phoenix 6 docs had, IKD how to do sysID
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> hopperMotor.setControl(voltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)

        );
    }


    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("hopper/Requested Velocity", angularVelocity);
        hopperMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        hopperMotor.stopMotor();
    }

    ControlRequest getControlRequest() {
        return hopperMotor.getAppliedControl();
    }

    public static SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

        @Override
        public void subsystemPeriodic() {
            BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
            Logger.recordOutput("hopper/Velocity", velocitySignal.getValue());
            Logger.recordOutput("hopper/Voltage", voltageSignal.getValue());
            Logger.recordOutput("hopper/Current", currentSignal.getValue());
        }


    }