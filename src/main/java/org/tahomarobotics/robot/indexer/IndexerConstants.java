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
package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;

import org.tahomarobotics.robot.util.Identity;

import static edu.wpi.first.units.Units.*;

public class IndexerConstants {
    static final double INDEXER_GEAR_RATIO;

    // First roller in the indexer to touch the fuel on Bearodactyl
    static final double INDEXER_FRONT_GEAR_RATIO = (15d / 12d) * (20d / 20d); // Previous: (28d / 14d) * (20d / 18d)

    // Tied for last roller in the indexer to touch the fuel before the shooter wheels on Bearodactyl
    static final double INDEXER_BACK_GEAR_RATIO = (24d / 20d) * (24d / 18d); // Previous Chezy pits: (26d / 18d) * (24d / 18d) Previous: (36d / 18d) * (20d / 18d)

    public static final Distance INDEXER_WHEEL_RADIUS = Inches.of(1.1);

    static final AngularVelocity INDEX_SPEED = RotationsPerSecond.of(40);
    static final AngularVelocity PASS_SPEED = RotationsPerSecond.of(40);
    static final AngularVelocity EJECT_SPEED = RotationsPerSecond.of(-20);
    static final AngularVelocity EJECT_THRESHOLD = RotationsPerSecond.of(5);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(20000);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(100);

    static AngularVelocity getVelocityForDistance(Distance distance) {
        // Placeholder function until final function is derived
        return INDEX_SPEED;
    }

    // -- Identity-Dependent Constants --

    static final TalonFXConfiguration INDEXER_MOTOR_CONFIG;
    static final TalonFXConfiguration INDEXER_REAR_MOTOR_CONFIG;

    static final Current INDEXER_REAR_MOTOR_UPPER_CURRENT_LIMIT = Amps.of(40);
    static final Time INDEXER_REAR_MOTOR_CURRENT_LIMIT_TIME = Seconds.of(4);

    static final Current INDEXER_MOTOR_CURRENT_LIMIT = Amps.of(45);

    // System Check Currents

    private static final double NOMINAL_THRESHOLD;
    private static final double FRONT_CURRENT_AVERAGE;
    private static final double BACK_CURRENT_AVERAGE;
    public static final Current INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT;
    public static final Current INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT;
    public static final Current INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT;
    public static final Current INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT;

    static {
        switch (Identity.getIdentity()) {
            case BEARODACTYL:
                INDEXER_GEAR_RATIO = (18.0/24.0) * (54.0/18.0);
                INDEXER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.16059)
                                        .withKS(0.42788)
                                        .withKV(0.21645)
                                        .withKA(0.0074507)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive))
                        .withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                                .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000))
                        .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(INDEXER_FRONT_GEAR_RATIO));
                INDEXER_REAR_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.5037)
                                        .withKS(0.46052)
                                        .withKV(0.16107)
                                        .withKA(0.010475)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive))
                        .withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                                .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000))
                        .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(INDEXER_BACK_GEAR_RATIO))
                        .withCurrentLimits(new CurrentLimitsConfigs()
                                .withSupplyCurrentLowerLimit(INDEXER_REAR_MOTOR_UPPER_CURRENT_LIMIT)
                                .withSupplyCurrentLowerTime(INDEXER_REAR_MOTOR_CURRENT_LIMIT_TIME));
                NOMINAL_THRESHOLD = 0.20;
                FRONT_CURRENT_AVERAGE = 20.1094;
                BACK_CURRENT_AVERAGE = 36.2613;
                INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT = Amps.of(FRONT_CURRENT_AVERAGE + (FRONT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT = Amps.of(FRONT_CURRENT_AVERAGE - (FRONT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT = Amps.of(BACK_CURRENT_AVERAGE + (BACK_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT = Amps.of(BACK_CURRENT_AVERAGE - (BACK_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                break;
            case HINDENBEARG_MK2:
            case SIMULATION:
            default:
                INDEXER_GEAR_RATIO = (28.0/16.0);
                INDEXER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.016216) // 0.016216
                                        .withKS(0.062964) // 0.062964
                                        .withKV(0.25697) // 0.25697
                                        .withKA(0.0059751*2) // 0.0059751*2
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive))
                        .withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                                .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000))
                        .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(INDEXER_FRONT_GEAR_RATIO))
                        .withCurrentLimits(new CurrentLimitsConfigs()
                                .withSupplyCurrentLimit(INDEXER_MOTOR_CURRENT_LIMIT));
                INDEXER_REAR_MOTOR_CONFIG = null;
                NOMINAL_THRESHOLD = 0.30;
                FRONT_CURRENT_AVERAGE = 3.5;
                BACK_CURRENT_AVERAGE = 0.07;
                INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT = Amps.of(FRONT_CURRENT_AVERAGE + (FRONT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT = Amps.of(FRONT_CURRENT_AVERAGE - (FRONT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT = Amps.of(BACK_CURRENT_AVERAGE + (BACK_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT = Amps.of(BACK_CURRENT_AVERAGE - (BACK_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                break;
        }
    }
}
