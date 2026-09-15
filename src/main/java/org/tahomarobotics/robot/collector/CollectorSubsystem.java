/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
// import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.*;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.COLLECTING;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.IDLE;

import java.util.function.Supplier;

public final class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX rightRollerMotor;
    private final TalonFX leftRollerMotor;
    private final TalonFX rightPivotMotor;
    private final TalonFX leftPivotMotor;
    private final VoltageOut rollerVoltageOut;
    private final VoltageOut pivotVoltageOut;

    private boolean hasBeenZeroed = false;

    private RollerState currentRollerState = RollerState.IDLE;
    private PivotState currentPivotState = PivotState.STOWED;

    // Disabled: spin hopper half a rotation after collecting for a while
    // private final Timer collectingTimer = new Timer();
    // private boolean isHopperHalfRotationRequested = false;
    //
    // void clearHopperHalfRotationRequest() {
    //     isHopperHalfRotationRequested = false;
    // }
    //
    // boolean isHopperHalfRotationRequested() {
    //     return isHopperHalfRotationRequested;
    // }

    private final StatusSignal<Voltage> leftRollerVoltageSignal;
    private final StatusSignal<AngularVelocity> leftRollerVelocitySignal;
    private final StatusSignal<Current> leftRollerCurrentSignal;
    private final StatusSignal<Voltage> rightRollerVoltageSignal;
    private final StatusSignal<AngularVelocity> rightRollerVelocitySignal;
    private final StatusSignal<Current> rightRollerCurrentSignal;

    private final StatusSignal<Voltage> rightPivotVoltageSignal;
    private final StatusSignal<AngularVelocity> rightPivotVelocitySignal;
    private final StatusSignal<Current> rightPivotCurrentSignal;
    private final StatusSignal<Angle> rightPivotPositionSignal;
    private final StatusSignal<Voltage> leftPivotVoltageSignal;
    private final StatusSignal<AngularVelocity> leftPivotVelocitySignal;
    private final StatusSignal<Current> leftPivotCurrentSignal;
    private final StatusSignal<Angle> leftPivotPositionSignal;

    enum RollerState {
        EJECTING(new MotionMagicVelocityVoltage(EJECTING_SPEED), EJECTING_SPEED),
        IDLE(new NeutralOut(), RotationsPerSecond.of(0)),
        COLLECTING(new MotionMagicVelocityVoltage(COLLECTING_SPEED), COLLECTING_SPEED),
        TUSH_PUSH(new MotionMagicVelocityVoltage(TUSH_PUSH_SPEED), TUSH_PUSH_SPEED);

        final ControlRequest controlRequest;
        final AngularVelocity angularVelocity;

        RollerState(ControlRequest controlRequest, AngularVelocity angularVelocity) {
            this.controlRequest = controlRequest;
            this.angularVelocity = angularVelocity;
        }

    }

    enum PivotState{
        DEPLOYED(new MotionMagicVoltage(DEPLOYED_POSITION), DEPLOYED_POSITION),
        STOWED(new MotionMagicVoltage(STOWED_POSITION), STOWED_POSITION),
        ZEROING(new VoltageOut(ZEROING_VOLTAGE), ZERO_POSITION),
        FIRST_PUSH(new MotionMagicVoltage(FIRST_TUSH_PUSH_POSITION), FIRST_TUSH_PUSH_POSITION),
        SECOND_PUSH(new MotionMagicVoltage(SECOND_TUSH_PUSH_POSITION), SECOND_TUSH_PUSH_POSITION),
        AUTO_TUSH_PUSH(new DynamicMotionMagicVoltage(SECOND_TUSH_PUSH_POSITION, TUSH_PUSH_PIVOT_VELOCITY, TUSH_PUSH_ACCELERATION), SECOND_TUSH_PUSH_POSITION),
        AUTO_TUSH_SHOVE_LOW(new TorqueCurrentFOC(TUSH_PUSH_CURRENT_LOW), SECOND_TUSH_PUSH_POSITION),
        AUTO_TUSH_SHOVE_HIGH(new TorqueCurrentFOC(TUSH_PUSH_CURRENT_HIGH), SECOND_TUSH_PUSH_POSITION);

        final ControlRequest controlRequest;
        final Angle angle;

        PivotState(ControlRequest controlRequest, Angle angle) {
            this.controlRequest = controlRequest;
            this.angle = angle;
        }
    }

    void setRollerState(RollerState rollerState) {
        currentRollerState = rollerState;
        ControlRequest controlRequest = rollerState.controlRequest;

        Logger.recordOutput("Collector/Roller/Requested Velocity", currentRollerState.angularVelocity.in(RotationsPerSecond));
        Logger.recordOutput("Collector/Roller/State", currentRollerState);

        leftRollerMotor.setControl(controlRequest);
        if (rightRollerMotor != null) {
            rightRollerMotor.setControl(controlRequest);
        }
    }

    void setPivotState(PivotState pivotState) {
        currentPivotState = pivotState;
        ControlRequest controlRequest = pivotState.controlRequest;

        Logger.recordOutput("Collector/Pivot/Requested Position", currentPivotState.angle.in(Degrees));
        Logger.recordOutput("Collector/Pivot/State", currentPivotState);
        Logger.recordOutput("Collector/Idling Pivot", false);
        
        rightPivotMotor.setControl(controlRequest);
        leftPivotMotor.setControl(controlRequest);
    }

    void reapplyPivotControlRequest() {
        rightPivotMotor.setControl(currentPivotState.controlRequest);
        leftPivotMotor.setControl(currentPivotState.controlRequest);
    }

    private final CollectorSimulation simulation;

    CollectorSubsystem() {
        leftRollerMotor = new TalonFX(COLLECTOR_LEFT_ROLLER_MOTOR_ID);
        rightPivotMotor = new TalonFX(COLLECTOR_RIGHT_PIVOT_MOTOR_ID);
        leftPivotMotor = new TalonFX(COLLECTOR_LEFT_PIVOT_MOTOR_ID);

        switch(Identity.getIdentity()) {
            case SIMULATION, HINDENBEARG_MK2 -> {
                rightRollerMotor = new TalonFX(RobotMap.COLLECTOR_RIGHT_ROLLER_MOTOR_ID);
                RobustConfigurator.tryConfigureTalonFX("rightRollerMotor", rightRollerMotor, COLLECTOR_RIGHT_ROLLER_MOTOR_CONFIG);
//                rightRollerMotor.setControl(new Follower(rightRollerMotor.getDeviceID(), MotorAlignmentValue.Opposed));

                rightRollerVoltageSignal = rightRollerMotor.getMotorVoltage();
                rightRollerVelocitySignal = rightRollerMotor.getVelocity();
                rightRollerCurrentSignal = rightRollerMotor.getSupplyCurrent();
                rightRollerMotor.optimizeBusUtilization();
            }
            default -> {
                rightRollerMotor = null;
                rightRollerVoltageSignal = null;
                rightRollerVelocitySignal = null;
                rightRollerCurrentSignal = null;
            }
        }

        rollerVoltageOut = new VoltageOut(0.0);
        pivotVoltageOut = new VoltageOut(0.0);

        RobustConfigurator.tryConfigureTalonFX("leftRollerMotor", leftRollerMotor, COLLECTOR_LEFT_ROLLER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("rightPivotMotor", rightPivotMotor, COLLECTOR_RIGHT_PIVOT_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("leftPivotMotor", leftPivotMotor, COLLECTOR_LEFT_PIVOT_MOTOR_CONFIG);

        leftRollerVoltageSignal = leftRollerMotor.getMotorVoltage();
        leftRollerVelocitySignal = leftRollerMotor.getVelocity();
        leftRollerCurrentSignal = leftRollerMotor.getSupplyCurrent();

        rightPivotVoltageSignal = rightPivotMotor.getMotorVoltage();
        rightPivotVelocitySignal = rightPivotMotor.getVelocity();
        rightPivotCurrentSignal = rightPivotMotor.getSupplyCurrent();
        rightPivotPositionSignal = rightPivotMotor.getPosition();

        leftPivotVoltageSignal = leftPivotMotor.getMotorVoltage();
        leftPivotVelocitySignal = leftPivotMotor.getVelocity();
        leftPivotCurrentSignal = leftPivotMotor.getSupplyCurrent();
        leftPivotPositionSignal = leftPivotMotor.getPosition();

        leftRollerMotor.optimizeBusUtilization();
        rightPivotMotor.optimizeBusUtilization();
        leftPivotMotor.optimizeBusUtilization();

        registerSysIdRoutine("Collector Rollers", createRollerSysIdRoutine());
        registerSysIdRoutine("Collector Right Pivot", createPivotSysIdRoutine());
        registerSysIdRoutine("Collector Left Pivot", createPivotSysIdRoutine());

        collectorRegisterSystemCheckRoutine("Collector", () ->
                collectorRollerSystemCheck()
                .alongWith(collectorPivotSystemCheck()),
                getSystemCheckMotors()
        );
    
        simulation = Robot.isReal() ? null : new CollectorSimulation(
                rightRollerMotor.getSimState(), leftRollerMotor.getSimState(), leftPivotMotor.getSimState(), rightPivotMotor.getSimState()
        );

        //creates and binds a zeroing command to run the first time the robot is enabled
        setupZeroing();

        RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> disableFasterCollector(true)));
        Logger.recordOutput("Collector/Roller Current Limit Enabled", false);

        new Trigger(this::shouldIdlePivot).and(RobotModeTriggers.teleop()).onTrue(Commands.runOnce(this::idlePivot));
    }

    private void idlePivot() {
        leftPivotMotor.setControl(new NeutralOut());
        rightPivotMotor.setControl(new NeutralOut());
        Logger.recordOutput("Collector/Idling Pivot", true);
    }

    private boolean shouldIdlePivot() {
        return currentPivotState == PivotState.DEPLOYED 
            && leftPivotPositionSignal.isNear(DEPLOYED_POSITION, DEPLOYED_TOLERANCE)
            && rightPivotPositionSignal.isNear(DEPLOYED_POSITION, DEPLOYED_TOLERANCE);
    }

    private boolean shouldStopIdlePivot() {
        return currentPivotState == PivotState.DEPLOYED 
            && !(leftPivotPositionSignal.isNear(DEPLOYED_POSITION, DEPLOYED_TOLERANCE)
                && rightPivotPositionSignal.isNear(DEPLOYED_POSITION, DEPLOYED_TOLERANCE));
    }

    private void collectorRegisterSystemCheckRoutine (String routineName, Supplier<Command> command, SystemCheckMotor... motors) {
        registerSystemCheckRoutine(routineName, command, motors);
    }

    public Command collectorRollerSystemCheck() {
        return Commands.run(() -> setRollerState(COLLECTING)).withTimeout(5)
                .andThen(Commands.runOnce(() -> setRollerState(IDLE)))
                .withName("collectorRollerSystemCheck"); 
    }

    public Command collectorPivotSystemCheck() {
        return Commands.runOnce(() -> setPivotState(CollectorSubsystem.PivotState.DEPLOYED))
                        .andThen(Commands.waitSeconds(1))
                .andThen(Commands.runOnce(() -> setPivotState(CollectorSubsystem.PivotState.STOWED))
                        .andThen(Commands.waitSeconds(1)))
                .andThen(Commands.runOnce(() -> setPivotState(CollectorSubsystem.PivotState.DEPLOYED))
                        .andThen(Commands.waitSeconds(1)))
                .andThen(Commands.runOnce(() -> setPivotState(CollectorSubsystem.PivotState.STOWED)))
                .withName("collectorPivotSystemCheck");
    }

    public void disableFasterCollector(boolean enabled) {
        CurrentLimitsConfigs cfg = new CurrentLimitsConfigs();
        leftRollerMotor.getConfigurator().refresh(cfg);
        leftRollerMotor.getConfigurator().apply(cfg.withSupplyCurrentLimit(LOWER_COLLECTOR_ROLLER_SUPPLY_CURRENT_LIMIT)
            .withSupplyCurrentLimitEnable(enabled));
        if (rightRollerMotor != null) {
            rightRollerMotor.getConfigurator().apply(cfg);
        }

        org.tinylog.Logger.info("Set collector roller current limit enabled: " + enabled);
        Logger.recordOutput("Collector/Roller Current Limit Enabled", enabled);
    }

    private SystemCheckMotor[] getSystemCheckMotors() {
        switch (Identity.getIdentity()) {
            case BEARODACTYL -> {
                return new SystemCheckMotor[] {
                    new SystemCheckMotor(
                        "Collector Left Roller",
                        rightRollerMotor,
                        COLLECTOR_RIGHT_ROLLER_MIN_NOMINAL_CURRENT,
                        COLLECTOR_RIGHT_ROLLER_MAX_NOMINAL_CURRENT),
                    new SystemCheckMotor(
                        "Collector Left Pivot",
                        leftPivotMotor,
                        COLLECTOR_LEFT_PIVOT_MIN_NOMINAL_CURRENT, 
                        COLLECTOR_LEFT_PIVOT_MAX_NOMINAL_CURRENT),
                    new SystemCheckMotor(
                        "Collector Right Pivot",
                        rightPivotMotor,
                        COLLECTOR_RIGHT_PIVOT_MIN_NOMINAL_CURRENT,
                        COLLECTOR_RIGHT_PIVOT_MAX_NOMINAL_CURRENT)
                };
            }

            default -> {
                return new SystemCheckMotor[] {
                    new SystemCheckMotor(
                        "Collector Left Roller",
                        leftRollerMotor,
                        COLLECTOR_LEFT_ROLLER_MIN_NOMINAL_CURRENT,
                        COLLECTOR_LEFT_ROLLER_MAX_NOMINAL_CURRENT),
                    new SystemCheckMotor(
                        "Collector Right Roller",
                        rightRollerMotor,
                        COLLECTOR_RIGHT_ROLLER_MIN_NOMINAL_CURRENT,
                        COLLECTOR_RIGHT_ROLLER_MAX_NOMINAL_CURRENT),
                    new SystemCheckMotor(
                        "Collector Left Pivot",
                        leftPivotMotor,
                        COLLECTOR_LEFT_PIVOT_MIN_NOMINAL_CURRENT, 
                        COLLECTOR_LEFT_PIVOT_MAX_NOMINAL_CURRENT),
                    new SystemCheckMotor(
                        "Collector Right Pivot",
                        rightPivotMotor,
                        COLLECTOR_RIGHT_PIVOT_MIN_NOMINAL_CURRENT,
                        COLLECTOR_RIGHT_PIVOT_MAX_NOMINAL_CURRENT)
                };
            }
        }
    }

    RollerState getCurrentRollerState() {
        return currentRollerState;
    }

    PivotState getCurrentPivotState()  {
        return currentPivotState;
    }

    public AngularVelocity getRightPivotVelocity() {
        return rightPivotVelocitySignal.getValue();
    }

    public AngularVelocity getLeftPivotVelocity() {
        return leftPivotVelocitySignal.getValue();
    }

   private void zeroPivotMotor() {
       rightPivotMotor.setPosition(ZERO_POSITION);
       leftPivotMotor.setPosition(ZERO_POSITION);
       hasBeenZeroed = true;
   }

   private void setupZeroing() {
       Trigger isZeroed = new Trigger(() -> this.hasBeenZeroed);
        RobotModeTriggers.teleop()
            .and(isZeroed.negate())
            .onTrue(getZeroingCommand());
   }

    public Command getZeroingCommand() {
        return this.runOnce(() -> org.tinylog.Logger.info("Zeroing collector pivot motor..."))
            .andThen(this.runOnce(() -> setPivotState(PivotState.ZEROING)))
            .andThen(Commands.waitSeconds(ZEROING_DELAY))
            .andThen(Commands.waitUntil(() ->
                    this.getLeftPivotVelocity().isNear(RotationsPerSecond.of(0), PIVOT_ZERO_VELOCITY_THRESHOLD)
                    && this.getRightPivotVelocity().isNear(RotationsPerSecond.of(0), PIVOT_ZERO_VELOCITY_THRESHOLD)))
            .andThen(this.runOnce(this::zeroPivotMotor))
            .andThen(this.runOnce(() -> setPivotState(PivotState.STOWED))
                    .andThen(runOnce(() -> org.tinylog.Logger.info("Zeroed collector pivot motor"))).withName("Zero Collector Pivot Motor"));
    }

    public Command getAutoZeroingCommand() {
        return this.runOnce(() -> org.tinylog.Logger.info("Zeroing collector pivot motor..."))
            .andThen(this.runOnce(() -> setPivotState(PivotState.ZEROING)))
            .andThen(this.runOnce(this::zeroPivotMotor))
            .andThen(this.runOnce(() -> setPivotState(PivotState.STOWED))
                    .andThen(runOnce(() -> org.tinylog.Logger.info("Zeroed collector pivot motor"))).withName("Zero Collector Pivot Motor"));
    }

    @Override
    public void subsystemPeriodic() {
        // updateCollectingTimer(); // Disabled: spin hopper half a rotation after collecting for a while

        if (rightRollerMotor != null) {
            BaseStatusSignal.refreshAll(rightRollerVoltageSignal, rightRollerVelocitySignal, rightRollerCurrentSignal,
            leftRollerVoltageSignal, leftRollerVelocitySignal,leftRollerCurrentSignal,
            rightPivotVoltageSignal, rightPivotVelocitySignal, rightPivotCurrentSignal, rightPivotPositionSignal,
            leftPivotVoltageSignal, leftPivotVelocitySignal, leftPivotCurrentSignal, leftPivotPositionSignal,
            leftPivotMotor.getTorqueCurrent(), rightPivotMotor.getTorqueCurrent());
            Logger.recordOutput("Collector/Roller/Right Velocity", rightRollerVelocitySignal.getValue().in(RotationsPerSecond));
            Logger.recordOutput("Collector/Roller/Right Voltage", rightRollerVoltageSignal.getValue());
            Logger.recordOutput("Collector/Roller/Right Current", rightRollerCurrentSignal.getValue());
            Logger.recordOutput("Collector/Pivot/Right Torque Current", leftPivotMotor.getTorqueCurrent().getValue());
            Logger.recordOutput("Collector/Pivot/Left Torque Current", rightPivotMotor.getTorqueCurrent().getValue());
        } else {
            BaseStatusSignal.refreshAll(leftRollerVoltageSignal, leftRollerVelocitySignal,leftRollerCurrentSignal,
            rightPivotVoltageSignal, rightPivotVelocitySignal, rightPivotCurrentSignal, rightPivotPositionSignal,
            leftPivotVoltageSignal, leftPivotVelocitySignal, leftPivotCurrentSignal, leftPivotPositionSignal);
        }
        
        Logger.recordOutput("Collector/Roller/Left Velocity", leftRollerVelocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Roller/Left Voltage", leftRollerVoltageSignal.getValue());
        Logger.recordOutput("Collector/Roller/Left Current", leftRollerCurrentSignal.getValue());

        Logger.recordOutput("Collector/Pivot/Right Velocity", rightPivotVelocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Pivot/Right Voltage", rightPivotVoltageSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Right Current", rightPivotCurrentSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Right Position", rightPivotPositionSignal.getValue().in(Degrees));
        Logger.recordOutput("Collector/Pivot/Left Velocity", leftPivotVelocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Pivot/Left  Voltage", leftPivotVoltageSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Left Current", leftPivotCurrentSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Left Position", leftPivotPositionSignal.getValue().in(Degrees));

        if (shouldStopIdlePivot()) {
            reapplyPivotControlRequest();
        }
    }

    // Disabled: spin hopper half a rotation after collecting for a while
    // private void updateCollectingTimer() {
    //     if (currentRollerState == RollerState.COLLECTING) {
    //         if (!collectingTimer.isRunning()) {
    //             collectingTimer.restart();
    //         } else if (collectingTimer.hasElapsed(COLLECTING_THRESHOLD.in(Seconds))) {
    //             isHopperHalfRotationRequested = true;
    //             collectingTimer.reset();
    //         }
    //     } else {
    //         collectingTimer.stop();
    //         collectingTimer.reset();
    //         isHopperHalfRotationRequested = false;
    //     }
    //
    //     Logger.recordOutput("Collector/Collecting Elapsed", collectingTimer.get());
    //     Logger.recordOutput("Collector/Hopper Half Rotation Requested", isHopperHalfRotationRequested);
    // }

    public CollectorSimulation getSimulation() {
        return simulation;
    }

    private SysIdRoutine createRollerSysIdRoutine() {
        return new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> {
                            leftRollerMotor.setControl(rollerVoltageOut.withOutput(volts.in(Volts)));
                            if (rightRollerMotor != null) {
                                rightRollerMotor.setControl(rollerVoltageOut.withOutput(volts.in(Volts)));
                            }
                        },
                        null,
                        this)
        );
    }

    private SysIdRoutine createPivotSysIdRoutine() {
        return new SysIdRoutine(new SysIdRoutine.Config(
                Volts.of(0.25).per(Second),
                Volts.of(1.5),
                null,
                state -> SignalLogger.writeString("State", state.toString())
        ),
                new SysIdRoutine.Mechanism(
                        (volts) -> {
                            rightPivotMotor.setControl(pivotVoltageOut.withOutput(volts.in(Volts)));
                            leftPivotMotor.setControl(pivotVoltageOut.withOutput(volts.in(Volts)));
                        },
                        null,
                        this)
        );
    }

    public Supplier<Angle> getPivotAngleSupplier() {
        return () -> rightPivotPositionSignal.getValue();
    }

    public Angle getPivotAngle() {
        return rightPivotPositionSignal.getValue();
    }

    @Override
    public Current getTotalCurrent() {
        return rightRollerMotor != null
            ? leftRollerCurrentSignal.getValue()
                .plus(rightRollerCurrentSignal.getValue())
                .plus(leftPivotCurrentSignal.getValue())
                .plus(rightPivotCurrentSignal.getValue())
            : leftRollerCurrentSignal.getValue()
                .plus(leftPivotCurrentSignal.getValue())
                .plus(rightPivotCurrentSignal.getValue());
    }
}
