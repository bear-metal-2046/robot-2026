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
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import edu.wpi.first.units.AngularAccelerationUnit;
import edu.wpi.first.units.measure.*;

import static edu.wpi.first.units.Units.*;

import org.tahomarobotics.robot.util.Identity;

public class CollectorConstants {
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(40);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(-25);
    static final AngularVelocity TUSH_PUSH_SPEED = RotationsPerSecond.of(10);

    // Disabled: spin hopper half a rotation after collecting for a while
    // Collecting threshold before spinning hopper half a rotation to get balls partly into superstructure
    // static final Time COLLECTING_THRESHOLD = Seconds.of(5);

    static final AngularVelocity TUSH_PUSH_PIVOT_VELOCITY = RotationsPerSecond.of(0.5);
    static final AngularAcceleration TUSH_PUSH_ACCELERATION = RotationsPerSecondPerSecond.of(1.5);

    static final Current TUSH_PUSH_CURRENT_LOW = Amps.of(10.0);
    static final Current TUSH_PUSH_CURRENT_HIGH = Amps.of(95.0);

    static final AngularAcceleration ROLLER_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity ROLLER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    static final AngularAcceleration PIVOT_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(20);
    static final AngularVelocity PIVOT_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(2);

    static final Voltage ZEROING_VOLTAGE = Volts.of(1);
    static final Current PUSHING_TORQUE_CURRENT = Amps.of(60.0);

    static final Current COLLECTOR_PIVOT_SUPPLY_CURRENT_LIMIT = Amps.of(20);
    static final Current COLLECTOR_ROLLER_SUPPLY_CURRENT_LIMIT = Amps.of(40); // Auto
    static final Current LOWER_COLLECTOR_ROLLER_SUPPLY_CURRENT_LIMIT = Amps.of(30); // Tele-op

    // Tush Push Dynamic Motion Magic Voltage Constants
    static final AngularVelocity TUSH_PUSH_ANGULAR_VELOCITY = RotationsPerSecond.of(0.25);
    static final AngularAcceleration TUSH_PUSH_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(10);
    static final Velocity<AngularAccelerationUnit> TUSH_PUSH_JERK = RotationsPerSecondPerSecond.per(Second).of(5000);
  
    static final Angle DEPLOYED_POSITION;
    static final Angle STOWED_POSITION = Degrees.of(107);
    static final Angle FIRST_TUSH_PUSH_POSITION = Degrees.of(85);
    static final Angle SECOND_TUSH_PUSH_POSITION = Degrees.of(110);
    static final Angle TUSH_PUSH_IDLE_ROLLER_POSITION = Degrees.of(45);
    static final Angle ZERO_POSITION = Degrees.of(125);
    static final Angle DEPLOYED_TOLERANCE = Degrees.of(7);

    static final double ZEROING_DELAY = 0.05; //seconds
    public static final AngularVelocity PIVOT_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(1); // less than a degree/second counts as stopped
        
    // Identity-Dependent constants //

    static final double PIVOT_GEAR_RATIO;
    // Average of the bottom roller and the top roller gear ratios, mainly done for sim
    static final double ROLLER_GEAR_RATIO;

    static final Slot0Configs COLLECTOR_PIVOT_GAINS;
    static final Slot0Configs COLLECTOR_ROLLER_GAINS;

    static final Current COLLECTOR_LEFT_PIVOT_MIN_NOMINAL_CURRENT;
    static final Current COLLECTOR_RIGHT_PIVOT_MIN_NOMINAL_CURRENT;
    static final Current COLLECTOR_LEFT_PIVOT_MAX_NOMINAL_CURRENT;
    static final Current COLLECTOR_RIGHT_PIVOT_MAX_NOMINAL_CURRENT;

    static final Current COLLECTOR_RIGHT_ROLLER_MIN_NOMINAL_CURRENT;
    static final Current COLLECTOR_LEFT_ROLLER_MIN_NOMINAL_CURRENT;
    static final Current COLLECTOR_RIGHT_ROLLER_MAX_NOMINAL_CURRENT;
    static final Current COLLECTOR_LEFT_ROLLER_MAX_NOMINAL_CURRENT;

    static final double NOMINAL_RANGE;
    static final double COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE;
    static final double COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE;
    static final double COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE;
    static final double COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE;

    static {
        switch (Identity.getIdentity()) {
            case BEARODACTYL:
                PIVOT_GEAR_RATIO = (72d / 9d) * (36d / 12d);
                ROLLER_GEAR_RATIO = ((36d / 12d) + (36d / 12d) * (18d / 20d) * (20d / 18d))/2;
                DEPLOYED_POSITION = Degrees.of(-11.0);
                COLLECTOR_ROLLER_GAINS = new Slot0Configs()
                        .withKP(0)
                        .withKI(0)
                        .withKS(0.12276)
                        .withKV(0.19782)
                        .withKA(0.043909)
                        .withKG(0);
                COLLECTOR_PIVOT_GAINS = new Slot0Configs()
                        .withKP(62.077)
                        .withKD(1.906)
                        //     .withKS(0.22321)
                        .withKV(1.0615)
                        //     .withKA(1.0943)
                        .withKG(0.3457);
                
                NOMINAL_RANGE = 0.2;
                COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE = 0.67;
                COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE = 6.9;
                COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE = 8.4;

                COLLECTOR_LEFT_PIVOT_MIN_NOMINAL_CURRENT = Amps.of(0.25);
                COLLECTOR_RIGHT_PIVOT_MIN_NOMINAL_CURRENT = Amps.of(0.25);
                COLLECTOR_LEFT_PIVOT_MAX_NOMINAL_CURRENT = Amps.of(3.5);
                COLLECTOR_RIGHT_PIVOT_MAX_NOMINAL_CURRENT = Amps.of(3.5);

                COLLECTOR_RIGHT_ROLLER_MIN_NOMINAL_CURRENT = Amps.of(3.0);
                COLLECTOR_RIGHT_ROLLER_MAX_NOMINAL_CURRENT = Amps.of(7.0);

                // Bearodactyl doesn't have a left collector roller motor
                COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE = 0;
                COLLECTOR_LEFT_ROLLER_MIN_NOMINAL_CURRENT = Amps.of(0);
                COLLECTOR_LEFT_ROLLER_MAX_NOMINAL_CURRENT = Amps.of(0);
                break;
            case HINDENBEARG_MK2:
            case SIMULATION:
            default:
                PIVOT_GEAR_RATIO = (72d / 14d) * (36d / 12d);
                ROLLER_GEAR_RATIO = 36d / 12d;
                DEPLOYED_POSITION = Degrees.of(-5.0);
                COLLECTOR_ROLLER_GAINS = new Slot0Configs()
                        .withKP(0)
                        .withKI(0)
                        .withKS(0.087585)
                        .withKV(0.3616)
                        .withKA(0.11305)
                        .withKG(0)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
                COLLECTOR_PIVOT_GAINS = new Slot0Configs()
                        .withKP(62.077)
                        .withKD(1.906)
                        //     .withKS(0.22321)
                        .withKV(1.0615)
                        //     .withKA(1.0943)
                        .withKG(0.3457);



                NOMINAL_RANGE = 0.30;
                COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE = 4.8;
                COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE = 4.5;
                COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE = 4.5;
                COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE = 6.9;

                COLLECTOR_LEFT_PIVOT_MIN_NOMINAL_CURRENT = Amps.of(COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE - (COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_RIGHT_PIVOT_MIN_NOMINAL_CURRENT = Amps.of( COLLECTOR_LEFT_PIVOT_CURRENT_AVERAGE - (COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_LEFT_PIVOT_MAX_NOMINAL_CURRENT = Amps.of(COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE + (COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_RIGHT_PIVOT_MAX_NOMINAL_CURRENT = Amps.of(COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE + (COLLECTOR_RIGHT_PIVOT_CURRENT_AVERAGE * NOMINAL_RANGE));

                COLLECTOR_LEFT_ROLLER_MIN_NOMINAL_CURRENT = Amps.of(COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE - (COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_RIGHT_ROLLER_MIN_NOMINAL_CURRENT = Amps.of(COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE - (COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_LEFT_ROLLER_MAX_NOMINAL_CURRENT = Amps.of(COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE + (COLLECTOR_LEFT_ROLLER_CURRENT_AVERAGE * NOMINAL_RANGE));
                COLLECTOR_RIGHT_ROLLER_MAX_NOMINAL_CURRENT = Amps.of(COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE + (COLLECTOR_RIGHT_ROLLER_CURRENT_AVERAGE * NOMINAL_RANGE));

                break;
        }
    }

    static final MotorOutputConfigs COLLECTOR_LEFT_ROLLER_OUTPUT_CONFIG = new MotorOutputConfigs()
                .withNeutralMode(NeutralModeValue.Coast)
                .withInverted(InvertedValue.CounterClockwise_Positive);

    static final MotorOutputConfigs COLLECTOR_RIGHT_ROLLER_OUTPUT_CONFIG = new MotorOutputConfigs()
                .withNeutralMode(NeutralModeValue.Coast)
                .withInverted(InvertedValue.Clockwise_Positive);

    static final TalonFXConfiguration BASE_COLLECTOR_ROLLER_MOTOR_CONFIG = new TalonFXConfiguration()
                .withSlot0(COLLECTOR_ROLLER_GAINS)
                .withMotionMagic(new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(ROLLER_MAX_ANGULAR_VELOCITY)
                        .withMotionMagicAcceleration(ROLLER_MAX_ANGULAR_ACCELERATION)
                        .withMotionMagicJerk(5000))
                .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                .withFeedback(new FeedbackConfigs()
                        .withSensorToMechanismRatio(ROLLER_GEAR_RATIO))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimit(COLLECTOR_ROLLER_SUPPLY_CURRENT_LIMIT));

    static final MotorOutputConfigs COLLECTOR_LEFT_PIVOT_OUTPUT_CONFIG = new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        // NOTE: Clockwise_Positive is a placeholder, find the real direction
                        .withInverted(InvertedValue.CounterClockwise_Positive);

    static final MotorOutputConfigs COLLECTOR_RIGHT_PIVOT_OUTPUT_CONFIG = new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        // NOTE: Clockwise_Positive is a placeholder, find the real direction
                        .withInverted(InvertedValue.Clockwise_Positive);

    static final ClosedLoopRampsConfigs COLLECTOR_PIVOT_CLOSED_LOOP_RAMPS_CONFIG = new ClosedLoopRampsConfigs()
                        .withTorqueClosedLoopRampPeriod(Seconds.of(1));

    static final TalonFXConfiguration BASE_COLLECTOR_PIVOT_MOTOR_CONFIG = new TalonFXConfiguration()
                .withSlot0(COLLECTOR_PIVOT_GAINS)
                .withMotionMagic(new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(PIVOT_MAX_ANGULAR_VELOCITY)
                        .withMotionMagicAcceleration(PIVOT_MAX_ANGULAR_ACCELERATION)
                        .withMotionMagicJerk(5000))
                .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                .withFeedback(new FeedbackConfigs()
                        .withSensorToMechanismRatio(PIVOT_GEAR_RATIO))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimit(COLLECTOR_PIVOT_SUPPLY_CURRENT_LIMIT));

    static final TalonFXConfiguration COLLECTOR_LEFT_ROLLER_MOTOR_CONFIG = BASE_COLLECTOR_ROLLER_MOTOR_CONFIG.clone().withMotorOutput(COLLECTOR_LEFT_ROLLER_OUTPUT_CONFIG);
    static final TalonFXConfiguration COLLECTOR_RIGHT_ROLLER_MOTOR_CONFIG = BASE_COLLECTOR_ROLLER_MOTOR_CONFIG.clone().withMotorOutput(COLLECTOR_RIGHT_ROLLER_OUTPUT_CONFIG);
    static final TalonFXConfiguration COLLECTOR_LEFT_PIVOT_MOTOR_CONFIG = BASE_COLLECTOR_PIVOT_MOTOR_CONFIG.clone()
                .withMotorOutput(COLLECTOR_LEFT_PIVOT_OUTPUT_CONFIG)
                .withClosedLoopRamps(COLLECTOR_PIVOT_CLOSED_LOOP_RAMPS_CONFIG);
    static final TalonFXConfiguration COLLECTOR_RIGHT_PIVOT_MOTOR_CONFIG = BASE_COLLECTOR_PIVOT_MOTOR_CONFIG.clone()
                .withMotorOutput(COLLECTOR_RIGHT_PIVOT_OUTPUT_CONFIG)
                .withClosedLoopRamps(COLLECTOR_PIVOT_CLOSED_LOOP_RAMPS_CONFIG);
}
