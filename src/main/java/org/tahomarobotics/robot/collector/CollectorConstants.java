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

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

public class CollectorConstants {
    //TODO: roller gear ratios vary between actual rollers, and none of those ratios are 18:12
    static final double ROLLER_GEAR_RATIO = 18d / 12d;
    //TODO: decide on actual speeds for collecting and ejecting
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(0);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(0);
    static final AngularAcceleration ROLLER_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity ROLLER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    //TODO: Find actual gear ratio
    static final double DEPLOY_GEAR_RATIO = 1;
    static final AngularAcceleration DEPLOY_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity DEPLOY_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);


    public enum RollerState {
        EJECTING(),
        IDLE(),
        COLLECTING()
    }

    static final double COLLECTOR_GEAR_RATIO = 18d / 12d;
    // NOTE: placeholder speeds; update when finalized.
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(30);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(-30);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    static final TalonFXConfiguration COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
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
                    //TODO: Clockwise_Positive is a placeholder, find the real direction
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(ROLLER_GEAR_RATIO));

    static final TalonFXConfiguration COLLECTOR_DEPLOY_MOTOR_CONFIG = new TalonFXConfiguration()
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
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(DEPLOY_MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(DEPLOY_MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(DEPLOY_GEAR_RATIO));
}