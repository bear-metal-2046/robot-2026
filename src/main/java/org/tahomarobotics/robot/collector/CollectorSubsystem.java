package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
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
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_DEPLOY_MOTOR_ID;
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_ROLLER_MOTOR_ID;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX rollerMotor;
    private final TalonFX deployMotor;
    private final VoltageOut rollerVoltageOut;
    private final VoltageOut deployVoltageOut;

    private RollerState currentRollerState = RollerState.IDLE;

    private final StatusSignal<Voltage> rollerVoltageSignal;
    private final StatusSignal<AngularVelocity> rollerVelocitySignal;
    private final StatusSignal<Current> rollerCurrentSignal;

    private final StatusSignal<Voltage> deployVoltageSignal;
    private final StatusSignal<AngularVelocity> deployVelocitySignal;
    private final StatusSignal<Current> deployCurrentSignal;

    static SysIdRoutine rollerSysIdRoutine;
    static SysIdRoutine deploySysIdRoutine;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    CollectorSubsystem() {
        rollerMotor = new TalonFX(COLLECTOR_ROLLER_MOTOR_ID);
        deployMotor = new TalonFX(COLLECTOR_DEPLOY_MOTOR_ID);
        rollerVoltageOut = new VoltageOut(0.0);
        deployVoltageOut = new VoltageOut(0.0);

        RobustConfigurator.tryConfigureTalonFX("rollerMotor", rollerMotor, COLLECTOR_ROLLER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("deployMotor", deployMotor, COLLECTOR_DEPLOY_MOTOR_CONFIG);

        rollerVoltageSignal = rollerMotor.getMotorVoltage();
        rollerVelocitySignal = rollerMotor.getVelocity();
        rollerCurrentSignal = rollerMotor.getSupplyCurrent();

        deployVoltageSignal = deployMotor.getMotorVoltage();
        deployVelocitySignal = deployMotor.getVelocity();
        deployCurrentSignal = deployMotor.getSupplyCurrent();

        SysIDChooser.register("Collector Rollers", rollerSysIdRoutine);
        SysIDChooser.register("Collector Deploy", deploySysIdRoutine);

        rollerSysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> rollerMotor.setControl(rollerVoltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)

        );

        deploySysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> deployMotor.setControl(deployVoltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)

        );
    }

    void setRollerAngularVelocity(AngularVelocity angularVelocity) {
        //positive velocities set the state to collecting, negative set it to ejecting
        currentRollerState = (angularVelocity.in(RotationsPerSecond) > 0) ? RollerState.COLLECTING : RollerState.EJECTING;
        Logger.recordOutput("collector/Requested Velocity", angularVelocity);
        rollerMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopRollerMotor() {
        currentRollerState = RollerState.IDLE;
        rollerMotor.stopMotor();
    }

    RollerState getCurrentRollerState() {
        return currentRollerState;
    }


    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(rollerVoltageSignal, rollerVelocitySignal, rollerCurrentSignal,
                deployVoltageSignal, deployVelocitySignal, deployCurrentSignal);
        Logger.recordOutput("collector/Roller/State", currentRollerState);
        Logger.recordOutput("collector/Roller/Velocity", rollerVelocitySignal.getValue());
        Logger.recordOutput("collector/Roller/Voltage", rollerVoltageSignal.getValue());
        Logger.recordOutput("collector/Roller/Current", rollerCurrentSignal.getValue());

        Logger.recordOutput("collector/Deploy/Velocity", deployVelocitySignal.getValue());
        Logger.recordOutput("collector/Deploy/Voltage", deployVoltageSignal.getValue());
        Logger.recordOutput("collector/Deploy/Current", deployCurrentSignal.getValue());
    }


}