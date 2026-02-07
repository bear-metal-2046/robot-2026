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
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;
import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

import java.util.function.Supplier;

public final class ShooterSubsystem extends AbstractSubsystem {

    private final StatusSignal<AngularVelocity> rightVelocity;
    private final StatusSignal<Current> rightCurrent;
    private final StatusSignal<Voltage> rightVoltage;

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

    private boolean isHoodZeroed = false;

    private final TalonFX rightShooterMotor = new TalonFX(RobotMap.RIGHT_SHOOTER_MOTOR_ID);
    private final TalonFX leftShooterMotor = new TalonFX(RobotMap.LEFT_SHOOTER_MOTOR_ID);
    private final TalonFX secondLeftShooterMotor = new TalonFX(RobotMap.SECOND_LEFT_SHOOTER_MOTOR_ID);
    private final TalonFX hoodMotor = new TalonFX(RobotMap.HOOD_MOTOR_ID);

    private final PositionVoltage hoodPositionRequest = new PositionVoltage(0);
    final ShooterSimulation simulation;

    ShooterSubsystem() {
        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("Right Shooter motor", rightShooterMotor, createShooterMotorConfig);
        RobustConfigurator.tryConfigureTalonFX("Hood Motor", hoodMotor, createHoodMotorConfig);

        leftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));
        secondLeftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));

        // right motor status signals
        rightVelocity = rightShooterMotor.getVelocity();
        rightCurrent = rightShooterMotor.getSupplyCurrent();
        rightVoltage = rightShooterMotor.getMotorVoltage();


        // left motor status signals
        leftVelocity = rightShooterMotor.getVelocity();
        leftCurrent = rightShooterMotor.getSupplyCurrent();
        leftVoltage = rightShooterMotor.getMotorVoltage();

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

        // These signals are the ones we want to have a very high resolution for.
        BaseStatusSignal.setUpdateFrequencyForAll(
                250,
                rightVelocity,
                rightVoltage,
                leftVelocity,
                leftVoltage,
                secondLeftVelocity,
                secondLeftVoltage);

        // These signals are still important, but we don't need resolution higher than the control loop frequency.
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                rightCurrent,
                leftCurrent,
                secondLeftCurrent,
                hoodVelocity,
                hoodVoltage,
                hoodCurrent,
                hoodPosition
        );

        simulation = new ShooterSimulation(rightShooterMotor.getSimState(), hoodMotor.getSimState());

        registerSysIdRoutine("Shooter Wheel", createShooterSysid());
        registerSysIdRoutine("Hood Motor", createHoodSysid());

        setupZeroing();

        Slot0Configs oldGains = createHoodMotorConfig.Slot0;
        SmartDashboard.putNumber("Hood kP", oldGains.kP);
        SmartDashboard.putNumber("Hood kI", oldGains.kI);
        SmartDashboard.putNumber("Hood kD", oldGains.kD);
        SmartDashboard.putNumber("Hood kS", oldGains.kS);
        SmartDashboard.putNumber("Hood kV", oldGains.kV);
        SmartDashboard.putNumber("Hood kA", oldGains.kA);
        SmartDashboard.putNumber("Hood kG", oldGains.kG);
        SmartDashboard.putData("Apply Hood Gains", Commands.runOnce(() -> {
                Slot0Configs newGains = new Slot0Configs()
                .withKP(SmartDashboard.getNumber("Hood kP", 0))
                .withKI(SmartDashboard.getNumber("Hood kI", 0))
                .withKD(SmartDashboard.getNumber("Hood kD", 0))
                .withKS(SmartDashboard.getNumber("Hood kS", 0))
                .withKV(SmartDashboard.getNumber("Hood kV", 0))
                .withKA(SmartDashboard.getNumber("Hood kA", 0))
                .withKG(SmartDashboard.getNumber("Hood kG", 0));

                hoodMotor.getConfigurator().apply(newGains);
                org.tinylog.Logger.info("Applied shooter hood gains");
        }).ignoringDisable(true));
    }

    private void setupZeroing() {
        Command zeroCommand = this.runOnce(() -> org.tinylog.Logger.info("Zeroing hood motor..."))
                .andThen(this.runOnce(() -> this.setVoltageHoodMotor(HOOD_ZERO_VOLTAGE)))
                .andThen(Commands.waitSeconds(ShooterConstants.HOOD_ZERO_WAIT_TIME_SEC)) // Wait for a moment to allow time for some movement to occur
                .andThen(Commands.waitUntil(() -> this.getHoodVelocity().isNear(RotationsPerSecond.of(0), ShooterConstants.HOOD_ZERO_VELOCITY_THRESHOLD)))
                .andThen(this.runOnce(this::zeroHoodMotor))
                .andThen(this.runOnce(() -> this.setVoltageHoodMotor(Volts.of(0))));

        Trigger isHoodZeroedTrigger = new Trigger(() -> isHoodZeroed);
        RobotModeTriggers.autonomous()
                .or(RobotModeTriggers.teleop())
                .and(isHoodZeroedTrigger.negate())
                .onTrue(zeroCommand);
    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Shooter/Requested Velocity", angularVelocity.in(RotationsPerSecond));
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
        hoodMotor.setControl(hoodPositionRequest.withPosition(angle));
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(rightCurrent, rightVoltage, rightVelocity,
                leftCurrent, leftVoltage, leftVelocity,
                secondLeftCurrent, secondLeftVoltage, secondLeftVelocity,
                hoodVelocity, hoodVoltage, hoodCurrent, hoodPosition,
                rightShooterMotor.getPosition(),
                leftShooterMotor.getPosition(),
                secondLeftShooterMotor.getPosition()
        );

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
}