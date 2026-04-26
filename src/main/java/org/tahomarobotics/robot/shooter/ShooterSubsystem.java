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
package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.HubShiftUtil;
import org.tahomarobotics.robot.util.RobustConfigurator;
import org.tahomarobotics.robot.util.Identity;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

import java.util.function.Supplier;

public final class ShooterSubsystem extends AbstractSubsystem {

    private final StatusSignal<AngularVelocity> rightVelocity;
    private final StatusSignal<Current> rightCurrent;
    private final StatusSignal<Voltage> rightVoltage;

    private final StatusSignal<AngularVelocity> secondRightVelocity;
    private final StatusSignal<Current> secondRightCurrent;
    private final StatusSignal<Voltage> secondRightVoltage;

    private final StatusSignal<AngularVelocity> leftVelocity;
    private final StatusSignal<Current> leftCurrent;
    private final StatusSignal<Voltage> leftVoltage;

    private final StatusSignal<AngularVelocity> secondLeftVelocity;
    private final StatusSignal<Current> secondLeftCurrent;
    private final StatusSignal<Voltage> secondLeftVoltage;

    private final StatusSignal<AngularVelocity> hoodVelocity;
    private final StatusSignal<Current> hoodCurrent;
    private final StatusSignal<Voltage> hoodVoltage;
    private final StatusSignal<Angle> hoodPosition;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private AngularVelocity targetVelocity = RotationsPerSecond.of(0);

    private boolean isHoodZeroed = false;
    private Distance distanceFudge;
    private final TalonFX rightShooterMotor = new TalonFX(RobotMap.RIGHT_SHOOTER_MOTOR_ID);
    private final TalonFX secondRightShooterMotor;
    private final TalonFX leftShooterMotor = new TalonFX(RobotMap.LEFT_SHOOTER_MOTOR_ID);
    private final TalonFX secondLeftShooterMotor = new TalonFX(RobotMap.SECOND_LEFT_SHOOTER_MOTOR_ID);
    private final TalonFX hoodMotor = new TalonFX(RobotMap.HOOD_MOTOR_ID);

    private final MotionMagicVoltage hoodPositionRequest = new MotionMagicVoltage(0);
    final ShooterSimulation simulation;

    private ShooterMode shooterMode = ShooterMode.SHOOTING;

    ShooterSubsystem() {
        switch(Identity.getIdentity()) {
            case SIMULATION, HINDENBEARG_MK2 -> {
                secondRightShooterMotor = new TalonFX(RobotMap.SECOND_RIGHT_SHOOTER_MOTOR_ID);
                RobustConfigurator.tryConfigureTalonFX("Bottom Right Shooter motor", secondRightShooterMotor, SHOOTER_MOTOR_CONFIG);
                secondRightShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Aligned));

                // -- Second Right Motor --

                secondRightVelocity = secondRightShooterMotor.getVelocity();
                secondRightCurrent = secondRightShooterMotor.getSupplyCurrent();
                secondRightVoltage = secondRightShooterMotor.getMotorVoltage();
            }
            default -> {
                secondRightShooterMotor = null;
                secondRightVelocity = null;
                secondRightCurrent = null;
                secondRightVoltage = null;
            }
        }

        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("Right Shooter motor", rightShooterMotor, SHOOTER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("Top Left Shooter motor", leftShooterMotor, SHOOTER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("Bottom Left Shooter motor", secondLeftShooterMotor, SHOOTER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("Hood Motor", hoodMotor, HOOD_MOTOR_CONFIG);

        leftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));
        secondLeftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));

        // right motor status signals
        rightVelocity = rightShooterMotor.getVelocity();
        rightCurrent = rightShooterMotor.getSupplyCurrent();
        rightVoltage = rightShooterMotor.getMotorVoltage();


        // left motor status signals
        leftVelocity = leftShooterMotor.getVelocity();
        leftCurrent = leftShooterMotor.getSupplyCurrent();
        leftVoltage = leftShooterMotor.getMotorVoltage();

        // second left motor status signals
        secondLeftVelocity = secondLeftShooterMotor.getVelocity();
        secondLeftCurrent = secondLeftShooterMotor.getSupplyCurrent();
        secondLeftVoltage = secondLeftShooterMotor.getMotorVoltage();

        hoodVelocity = hoodMotor.getVelocity();
        hoodCurrent = hoodMotor.getSupplyCurrent();
        hoodVoltage = hoodMotor.getMotorVoltage();
        hoodPosition = hoodMotor.getPosition();

        // Note that setUpdateFrequencyForAll also sets the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution
        // of the wpilog made by AdvantageKit.

        // These signals are still important, but we don't need resolution higher than the control loop frequency.
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                rightCurrent,
                leftCurrent,
                secondLeftCurrent,
                hoodVelocity,
                hoodVoltage,
                hoodCurrent,
                hoodPosition,
                rightVelocity,
                rightVoltage,
                leftVelocity,
                leftVoltage,
                secondLeftVelocity,
                secondLeftVoltage
        );

        hoodMotor.optimizeBusUtilization();
        leftShooterMotor.optimizeBusUtilization();
        rightShooterMotor.optimizeBusUtilization();
        secondLeftShooterMotor.optimizeBusUtilization();

        simulation = new ShooterSimulation(rightShooterMotor.getSimState(), hoodMotor.getSimState());

        registerSysIdRoutine("Shooter Wheel", createShooterSysid());
        registerSysIdRoutine("Hood Motor", createHoodSysid());

        shooterRegisterSystemCheckRoutine("Shooter", () ->
            Commands.runOnce(() -> setAngularVelocity(MAX_WHEEL_VELOCITY), this)
                .andThen(Commands.waitSeconds(5))
                .andThen(Commands.runOnce(this::stopShooterWheel, this))
                .andThen(Commands.runOnce(() -> setHoodAngle(MAX_HOOD_ANGLE), this))
                .andThen(Commands.waitSeconds(1))
                .andThen(Commands.runOnce(() -> setHoodAngle(MID_HOOD_ANGLE), this))
                .andThen(Commands.waitSeconds(1))
                .andThen(Commands.runOnce(() -> setHoodAngle(MIN_HOOD_ANGLE), this)),
            getSystemCheckMotors()
        );

        loadDistanceFudge();
        
        setupZeroing();
    }

    private SystemCheckMotor[] getSystemCheckMotors() {
        switch (Identity.getIdentity()) {
            case BEARODACTYL -> {
                return new SystemCheckMotor[] {
                    new SystemCheckMotor("Hood Motor",
                        hoodMotor,
                        ShooterConstants.HOOD_MIN_NOMINAL_CURRENT,
                        ShooterConstants.HOOD_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Right Shooter",
                        rightShooterMotor,
                        ShooterConstants.RIGHT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.RIGHT_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Left Shooter",
                        leftShooterMotor,
                        ShooterConstants.LEFT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.LEFT_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Second Left Shooter",
                        secondLeftShooterMotor,
                        ShooterConstants.SECOND_LEFT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.SECOND_LEFT_MAX_NOMINAL_CURRENT)
                };
            }

            default -> {
                return new SystemCheckMotor[] {
                    new SystemCheckMotor("Hood Motor",
                        hoodMotor,
                        ShooterConstants.HOOD_MIN_NOMINAL_CURRENT,
                        ShooterConstants.HOOD_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Right Shooter",
                        rightShooterMotor,
                        ShooterConstants.RIGHT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.RIGHT_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Second Right Shooter",
                        secondRightShooterMotor,
                        ShooterConstants.SECOND_RIGHT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.SECOND_RIGHT_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Left Shooter",
                        leftShooterMotor,
                        ShooterConstants.LEFT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.LEFT_MAX_NOMINAL_CURRENT),

                    new SystemCheckMotor("Second Left Shooter",
                        secondLeftShooterMotor,
                        ShooterConstants.SECOND_LEFT_MIN_NOMINAL_CURRENT,
                        ShooterConstants.SECOND_LEFT_MAX_NOMINAL_CURRENT)
                    };
                }
            }
    }

    private void shooterRegisterSystemCheckRoutine(String name, Supplier<Command> command, SystemCheckMotor ...motors) {
        registerSystemCheckRoutine(name, command, motors);
    }

    private void setupZeroing() {
        Trigger isHoodZeroedTrigger = new Trigger(() -> isHoodZeroed);
        RobotModeTriggers.teleop()
                .and(isHoodZeroedTrigger.negate())
                .onTrue(getZeroingCommand());
    }

    public Command getZeroingCommand() {
        return this.runOnce(() -> org.tinylog.Logger.info("Zeroing hood motor..."))
                        .andThen(this.runOnce(() -> this.setVoltageHoodMotor(HOOD_ZERO_VOLTAGE)))
                        .andThen(Commands.waitSeconds(ShooterConstants.HOOD_ZERO_WAIT_TIME_SEC))
                        .andThen(Commands.waitUntil(() -> this.getHoodVelocity().isNear(RotationsPerSecond.of(0), ShooterConstants.HOOD_ZERO_VELOCITY_THRESHOLD)))
                        .andThen(this.runOnce(this::zeroHoodMotor))
                        .andThen(this.runOnce(() -> this.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE)));
    }       

    void setAngularVelocity(AngularVelocity angularVelocity) {
        targetVelocity = angularVelocity;
        Logger.recordOutput("Shooter/Requested Velocity", targetVelocity);
        rightShooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    private AngularVelocity getHoodVelocity() {
        return hoodVelocity.getValue();
    }

    void stopShooterWheel() {
        Logger.recordOutput("Shooter/Requested Velocity", RotationsPerSecond.of(0));
        rightShooterMotor.stopMotor();
    }

    private void setVoltageHoodMotor(Voltage voltage) {
        hoodMotor.setControl(voltOut.withOutput(voltage));
    }

    private void zeroHoodMotor() {
        hoodMotor.setPosition(ShooterConstants.HOOD_ZERO_ANGLE);
        org.tinylog.Logger.info("Zeroed hood motor");
        isHoodZeroed = true;
    }

    void setHoodAngle(Angle angle) {
        Logger.recordOutput("Shooter/Requested Hood Angle", angle.in(Degrees));
        Angle finalAngle = Degrees.of(MathUtil.clamp(angle.in(Degrees), ShooterConstants.MIN_HOOD_ANGLE.in(Degrees), ShooterConstants.MAX_HOOD_ANGLE.in(Degrees)));
        if (!finalAngle.equals(angle)) {
            org.tinylog.Logger.error("Requested Shooter Hood position out of bounds.");
        }
        hoodMotor.setControl(hoodPositionRequest.withPosition(finalAngle));
    }

    public void increaseFudge(Distance amount){
        distanceFudge = distanceFudge.plus(amount);
        updateDistanceFudge();
    }
    public void decreaseFudge(Distance amount){
        distanceFudge = distanceFudge.minus(amount);
        updateDistanceFudge();
    }
    
    public Distance getDistanceFudge(){
        return distanceFudge;
    }

    public void updateDistanceFudge() {
        SmartDashboard.putNumber("Distance Fudge (Inches)", distanceFudge.in(Inches));
        Preferences.setDouble("Distance Fudge", distanceFudge.in(Inches));
    }

    public void loadDistanceFudge() {
        if (!Preferences.containsKey("Distance Fudge")) {
            org.tinylog.Logger.error("No distance fudge found, switching to default of 0 inches.");
        }

        distanceFudge = Inches.of(Preferences.getDouble("Distance Fudge", 0));
        SmartDashboard.putNumber("Distance Fudge (Inches)", distanceFudge.in(Inches));
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(
                rightCurrent, rightVoltage, rightVelocity,
                leftCurrent, leftVoltage, leftVelocity,
                secondLeftCurrent, secondLeftVoltage, secondLeftVelocity,
                hoodVoltage, hoodCurrent, hoodPosition, hoodVelocity
        );

        if (secondRightShooterMotor != null) {
            BaseStatusSignal.refreshAll(
                    secondRightCurrent, secondRightVoltage, secondRightVelocity
            );

            Logger.recordOutput("Shooter/Second Right Motor/Velocity", secondRightVelocity.getValue().in(RotationsPerSecond));
            Logger.recordOutput("Shooter/Second Right Motor/Current", secondRightCurrent.getValue());
            Logger.recordOutput("Shooter/Second Right Motor/Voltage", secondRightVoltage.getValue());
        }

        // Log shooter state
        Logger.recordOutput("Shooter/Mode", shooterMode.name());

        Logger.recordOutput("Shooter/Distance Fudge (Inches)", distanceFudge);

        Logger.recordOutput("Shooter/Right Motor/Velocity", rightVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Right Motor/Current", rightCurrent.getValue());
        Logger.recordOutput("Shooter/Right Motor/Voltage", rightVoltage.getValue());

        Logger.recordOutput("Shooter/Left Motor/Velocity", leftVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Left Motor/Current", leftCurrent.getValue());
        Logger.recordOutput("Shooter/Left Motor/Voltage", leftVoltage.getValue());

        Logger.recordOutput("Shooter/Second Left Motor/Velocity", secondLeftVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Second Left Motor/Current", secondLeftCurrent.getValue());
        Logger.recordOutput("Shooter/Second Left Motor/Voltage", secondLeftVoltage.getValue());

        Logger.recordOutput("Shooter/Hood Motor/Current", hoodCurrent.getValue());
        Logger.recordOutput("Shooter/Hood Motor/Voltage", hoodVoltage.getValue());
        Logger.recordOutput("Shooter/Hood Motor/Position", hoodPosition.getValue().in(Degrees));
        Logger.recordOutput("Shooter/Hood Velocity", getHoodVelocity());

        Logger.recordOutput("Shooter/Is At Target Speed", isAtTargetSpeed());
        Logger.recordOutput("Shooter/Is Hub Active", HubShiftUtil.getIsActive());

        // Logger.recordOutput("Shooter/Is Alliance Win Overridden", HubShiftUtil.getAllianceWinOverride().get());
        Logger.recordOutput("Shooter/Match time", HubShiftUtil.getOfficialShiftInfo());
        Logger.recordOutput("Shooter/Shift info", HubShiftUtil.getShiftedShiftInfo());
        // Logger.recordOutput("Shooter/Get first active alliance", HubShiftUtil.getFirstActiveAlliance());
    }

    // SysID
    private final SysIdRoutine createShooterSysid() {
        return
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

    private final SysIdRoutine createHoodSysid() {
        return
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                Volts.of(0.5).per(Second),
                                Volts.of(1), // Reduce dynamic step voltage to 4 to prevent brownout
                                Seconds.of(6), // Timeout of 6 seconds
                                // Log state with Phoenix SignalLogger class
                                (state) -> SignalLogger.writeString("state", state.toString())
                        ),
                        new SysIdRoutine.Mechanism(
                                (volts) -> hoodMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                                null,
                                this
                        )
                );
    }

    public Supplier<Angle> getHoodAngleSupplier() {
        return hoodPosition::getValue;
    }

    @Override
    public Current getTotalCurrent() {
        return rightCurrent.getValue().plus(leftCurrent.getValue()).plus(secondLeftCurrent.getValue()).plus(hoodCurrent.getValue());
    }

    ShooterMode getShooterMode() {
        return shooterMode;
    }

    void setShooterMode(ShooterMode mode) {
        shooterMode = mode;
        Logger.recordOutput("Shooter/Mode", mode.name());
        }



    enum ShooterMode {
        SHOOTING,
        PASSING,
        BACKWARDS
    }

    public boolean isPassing() {
        return shooterMode == ShooterMode.PASSING;
    }

    public boolean isAtTargetSpeed() {
        return rightVelocity.isNear(targetVelocity, ShooterConstants.SHOOTER_TARGET_VELOCITY_THRESHOLD);
    }
}