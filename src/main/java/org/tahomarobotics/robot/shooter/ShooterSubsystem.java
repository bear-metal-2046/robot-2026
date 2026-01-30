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
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;
import edu.wpi.first.wpilibj.Timer;


import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public final class ShooterSubsystem extends AbstractSubsystem {

    private final StatusSignal<AngularVelocity> rightVelocity;
    private final StatusSignal<Current> rightCurrent;
    private final StatusSignal<Voltage> rightVoltage;

    private final StatusSignal<AngularVelocity> leftVelocity;
    private final StatusSignal<Current> leftCurrent;
    private final StatusSignal<Voltage> leftVoltage;

    private final StatusSignal<AngularVelocity> hoodVelocity;
    private final StatusSignal<Current> hoodCurrent;
    private final StatusSignal<Voltage> hoodVoltage;
    private final StatusSignal<Angle> hoodPosition;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    private final TalonFX rightShooterMotor = new TalonFX(RobotMap.RIGHT_SHOOTER_MOTOR_ID);
    private final TalonFX leftShooterMotor = new TalonFX(RobotMap.LEFT_SHOOTER_MOTOR_ID);
    private final TalonFX hoodMotor = new TalonFX(RobotMap.HOOD_MOTOR_ID);

    private final PositionVoltage hoodPositionRequest = new PositionVoltage(0);
    private final Timer hoodZeroTimer = new Timer();
    private boolean hoodZeroed = false;
    final ShooterSimulation simulation;

    ShooterSubsystem() {
        SmartDashboard.putNumber(SHOOTER_RPS_DASHBOARD_KEY, FIRING_VELOCITY.in(RotationsPerSecond));

        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("Right Shooter motor", rightShooterMotor, createShooterMotorConfig);
        RobustConfigurator.tryConfigureTalonFX("Hood Motor", hoodMotor, createHoodMotorConfig);

        leftShooterMotor.setControl(new Follower(rightShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed));

        // right motor status signals
        rightVelocity = rightShooterMotor.getVelocity();
        rightCurrent = rightShooterMotor.getSupplyCurrent();
        rightVoltage = rightShooterMotor.getMotorVoltage();


        // left motor status signals
        leftVelocity = rightShooterMotor.getVelocity();
        leftCurrent = rightShooterMotor.getSupplyCurrent();
        leftVoltage = rightShooterMotor.getMotorVoltage();

        hoodVelocity = hoodMotor.getVelocity();
        hoodCurrent = hoodMotor.getSupplyCurrent();
        hoodVoltage = hoodMotor.getMotorVoltage();
        hoodPosition = hoodMotor.getPosition();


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

                hoodVelocity,
                hoodVoltage,
                hoodCurrent,
                hoodPosition,

                rightShooterMotor.getPosition(),
                leftShooterMotor.getPosition(),
                hoodMotor.getPosition()
        );

        simulation = new ShooterSimulation(rightShooterMotor.getSimState());

        registerSysIdRoutine("Shooter Wheel", createShooterSysid());
        registerSysIdRoutine("Hood Motor", createHoodSysid());

    }

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Shooter/Requested Velocity", angularVelocity.in(RotationsPerSecond));
        rightShooterMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        Logger.recordOutput("Shooter/Requested Velocity", RotationsPerSecond.of(0));
        rightShooterMotor.stopMotor();
    }

    private void setVoltageHoodMotor(Voltage voltage) {
        hoodMotor.setControl(voltOut.withOutput(voltage));
    }


    private void zeroHoodMotor() {
        hoodMotor.setPosition(0.0); // 0 rotations
        org.tinylog.Logger.info("Zeroed hood motor");

    }

    void setHoodAngle(Angle angle) {
        hoodMotor.setControl(hoodPositionRequest.withPosition(angle));
    }

    void startHoodZeroing() {
        hoodZeroTimer.restart();
        hoodZeroTimer.start();
        org.tinylog.Logger.info("Starting hood zeroing");
    }

    void updateHoodZeroing() {
        if (!hoodZeroed) {
            if (hoodZeroTimer.hasElapsed(HOOD_ZERO_TIME_SEC) && hoodVelocity.getValueAsDouble() < HOOD_ZERO_VELOCITY) {
                setVoltageHoodMotor(HOOD_ZERO_VOLTAGE);
                zeroHoodMotor();
                stopMotor();
                org.tinylog.Logger.info("Hood zeroing complete");
                hoodZeroed = true;
            }
        }
        else {
            org.tinylog.Logger.info("Hood already zeroed");
        }
    }

    boolean isHoodZeroed() {
        return hoodZeroed;
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(rightCurrent, rightVoltage, rightVelocity,
                leftCurrent, leftVoltage, leftVelocity, hoodVelocity, hoodVoltage,
                hoodCurrent, hoodPosition,
                rightShooterMotor.getPosition(),
                leftShooterMotor.getPosition(),
                hoodMotor.getPosition()
        );
        Logger.recordOutput("Shooter/Right Motor/Velocity", rightVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Right Motor/Current", rightCurrent.getValue());
        Logger.recordOutput("Shooter/Right Motor/Voltage", rightVoltage.getValue());

        Logger.recordOutput("Shooter/Left Motor/Velocity", leftVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Shooter/Left Motor/Current", leftCurrent.getValue());
        Logger.recordOutput("Shooter/Left Motor/Voltage", leftVoltage.getValue());

        Logger.recordOutput("Shooter/Hood Motor/Velocity", hoodVelocity.getValue());
        Logger.recordOutput("Shooter/Hood Motor/Current", hoodCurrent.getValue());
        Logger.recordOutput("Shooter/Hood Motor/Voltage", hoodVoltage.getValue());
        Logger.recordOutput("Shooter/Hood Motor/Position", hoodPosition.getValue());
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
                                null,         // Use default ramp rate (1 V/s)
                                Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                                null,          // Use default timeout (10 s)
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
}