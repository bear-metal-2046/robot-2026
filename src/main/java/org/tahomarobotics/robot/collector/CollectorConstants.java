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

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.*;

public class CollectorConstants {
    // NOTE: one roller is actually 1:1 but the rest have this gear ratio
    static final double ROLLER_GEAR_RATIO = 46d / 22d;
    // NOTE: placeholder speeds; update when finalized.
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(30);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(-30);
    static final AngularAcceleration ROLLER_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity ROLLER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    static final double PIVOT_GEAR_RATIO = 72d / 9d;
    static final AngularAcceleration PIVOT_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity PIVOT_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    //placeholder values, deployed should be at 0 according to Davis
    static final Angle DEPLOYED_POSITION = Degrees.of(0);
    static final Angle STOWED_POSITION = Degrees.of(90);
    static final Angle ZEROED_POSITION = Degrees.of(95);

    static final Voltage ZEROING_VOLTAGE = Volts.of(1);

    static final TalonFXConfiguration COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
    static final TalonFXConfiguration COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0.1)
                            .withKI(0)
                            .withKS(0)
                            .withKV(0.18)
                            .withKA(0)
                            .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    // NOTE: Clockwise_Positive is a placeholder, find the real direction
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(ROLLER_GEAR_RATIO));

    static final TalonFXConfiguration COLLECTOR_PIVOT_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0)
                            .withKI(0)
                            .withKS(0)
                            .withKV(0)
                            .withKA(0)
                            .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    // NOTE: Clockwise_Positive is a placeholder, find the real direction
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(ROLLER_GEAR_RATIO));

    static final TalonFXConfiguration COLLECTOR_PIVOT_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0)
                            .withKI(0)
                            .withKS(0)
                            .withKV(0)
                            .withKA(0)
                            .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    // NOTE: Clockwise_Positive is a placeholder, find the real direction
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(PIVOT_MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(PIVOT_MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(PIVOT_GEAR_RATIO));
                    .withSensorToMechanismRatio(PIVOT_GEAR_RATIO));
}