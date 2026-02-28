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

import edu.wpi.first.units.measure.*;

import static edu.wpi.first.units.Units.*;

import org.tahomarobotics.robot.util.Identity;

public class CollectorConstants {
    // Average of the bottom roller and the top roller gear ratios, mainly done for sim
    static final double ROLLER_GEAR_RATIO;;
    // NOTE: placeholder speeds; update when finalized.
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(30);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(-30);
    static final AngularAcceleration ROLLER_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity ROLLER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    static final double PIVOT_GEAR_RATIO;
    static final AngularAcceleration PIVOT_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(20);
    static final AngularVelocity PIVOT_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(4); 

    static final Voltage ZEROING_VOLTAGE = Volts.of(0.5);
    static final Voltage TUSH_PUSH_VOLTAGE = Volts.of(2.0);

    static final Current COLLECTOR_PIVOT_SUPPLY_CURRENT_LIMIT = Amps.of(20);

    //placeholder values, deployed should be at 0 according to Davis
    static final Angle DEPLOYED_POSITION = Degrees.of(-19);
    static final Angle STOWED_POSITION = Degrees.of(107);
    static final Angle ZERO_POSITION = Degrees.of(125);

    static final double ZEROING_DELAY = 0.1; //seconds
    public static final AngularVelocity PIVOT_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(1); // less than a degree/second counts as stopped

    static final TalonFXConfiguration COLLECTOR_ROLLER_MOTOR_CONFIG;
    static final TalonFXConfiguration COLLECTOR_PIVOT_MOTOR_CONFIG;
    
    static {
        switch (Identity.getIdentity()) {
            case COMP_BOT_B:
                PIVOT_GEAR_RATIO = (72d / 10d) * (36d / 12d);
                ROLLER_GEAR_RATIO = (20d / 12d + 46d / 22d * 20d / 30d)/2;
                COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(.37853)
                                        .withKI(0)
                                        .withKS(0.18396)
                                        .withKV(0.18159)
                                        .withKA(0.0056645)
                                        .withKG(0)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive))
                        .withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                                .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000))
                        .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(ROLLER_GEAR_RATIO));

                COLLECTOR_PIVOT_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(62.077)
                                        .withKD(1.906)
                                        //     .withKS(0.22321)
                                        .withKV(1.0615)
                                        //     .withKA(1.0943)
                                        .withKG(0.3457)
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
                                .withSensorToMechanismRatio(PIVOT_GEAR_RATIO))
                        .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimit(COLLECTOR_PIVOT_SUPPLY_CURRENT_LIMIT));
                break;
        default:
                PIVOT_GEAR_RATIO = (72d / 9d) * (36d / 12d);
                ROLLER_GEAR_RATIO = ((20d / 12d) + (20d / 12d) * (18d / 20d) * (20d / 18d))/2;
                COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(.37853)
                                        .withKI(0)
                                        .withKS(0.18396)
                                        .withKV(0.18159)
                                        .withKA(0.0056645)
                                        .withKG(0)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive))
                        .withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                                .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000))
                        .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(ROLLER_GEAR_RATIO));

                COLLECTOR_PIVOT_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(62.077)
                                        .withKD(1.906)
                                        //     .withKS(0.22321)
                                        .withKV(1.0615)
                                        //     .withKA(1.0943)
                                        .withKG(0.3457)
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
                                .withSensorToMechanismRatio(PIVOT_GEAR_RATIO))
                        .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimit(COLLECTOR_PIVOT_SUPPLY_CURRENT_LIMIT));
        }
    }
}