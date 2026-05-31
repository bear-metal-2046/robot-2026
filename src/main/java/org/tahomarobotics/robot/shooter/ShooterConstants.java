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

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.tahomarobotics.robot.util.Identity;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.units.measure.*;

import static edu.wpi.first.units.Units.*;

public class ShooterConstants {
    public static final double HOOD_GEAR_RATIO;

    public static final Voltage HOOD_ZERO_VOLTAGE = Volts.of(-1);
    public static final double HOOD_ZERO_WAIT_TIME_SEC = 0.15;
    public static final AngularVelocity HOOD_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(0.5);

    public static final AngularVelocity SHOOTER_TARGET_VELOCITY_THRESHOLD = RotationsPerSecond.of(3);
   
    public static final Angle HOOD_ZERO_ANGLE = switch (Identity.getIdentity()) {
        case HINDENBEARG_MK2 -> Degrees.of(-10);
        case BEARODACTYL, SIMULATION -> Degrees.of(-10);
    };

    public static final Angle MIN_HOOD_ANGLE = switch(Identity.getIdentity()) {
        case HINDENBEARG_MK2 -> Degrees.of(-9);
        case BEARODACTYL, SIMULATION -> Degrees.of(-8);
    };
    public static final Angle MID_HOOD_ANGLE = Degrees.of(20);
    public static final Angle MAX_HOOD_ANGLE = switch(Identity.getIdentity()) {
        case HINDENBEARG_MK2 -> Degrees.of(45);
        case BEARODACTYL, SIMULATION -> Degrees.of(50);
    };

    public static final AngularVelocity BACKWARDS_SHOT_SPEED = RotationsPerSecond.of(42.5);

    public static final Angle HOOD_BACKWARDS_ANGLE = switch (Identity.getIdentity()) {
        case BEARODACTYL -> MIN_HOOD_ANGLE;
        case HINDENBEARG_MK2, SIMULATION -> Degrees.of(-9);
    };

    public static final Time SHOOT_TOF = Seconds.of(1.25);
    public static final Time PASS_TOF = Seconds.of(2
    );


    public static final Distance SHOOTER_WHEEL_RADIUS = Inches.of(2);
    static final AngularVelocity MAX_WHEEL_VELOCITY = RotationsPerSecond.of(100);
    static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(45);
    static final AngularAcceleration MAX_WHEEL_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(60);

    static final AngularVelocity MAX_HOOD_VELOCITY = RotationsPerSecond.of(100);
    static final AngularAcceleration MAX_HOOD_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);

    private static final InterpolatingDoubleTreeMap SHOOTER_TREE_MAP_FEET_TO_DEGREES = new InterpolatingDoubleTreeMap();

    static {
        switch (Identity.getIdentity()) {
                case BEARODACTYL -> {
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(3.966, 13.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(4.993, 14.5);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(5.934, 16.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(6.912, 17.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(7.913, 18.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(8.984, 19.5);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(9.896, 20.75);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(10.964, 21.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(12.027, 22.5);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(12.994, 23.5);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(14.021, 25.5);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(17.006, 29.0);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(17.069, 30.0);
                }
                case HINDENBEARG_MK2, SIMULATION -> {
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(0.0, 4.21319796954);
                        SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(20.0, 30.6091370558);
                }
        }
    }

    public record ShooterSolution(
            AngularVelocity velocity,
            Angle hoodAngle
    ) {}

   static ShooterSolution getShooterSolution(Distance distance) {
        double value = SHOOTER_TREE_MAP_FEET_TO_DEGREES.get(distance.in(Feet));
        Angle angle = Degrees.of(value);
        AngularVelocity velocity = RotationsPerSecond.of(1.5 * 0.8 * distance.in(Feet) + 39.705);

        return new ShooterSolution(
                velocity,
                angle
        );
   }

    // -- Identity-Dependent Constants --
    public static final double SHOOTER_GEAR_RATIO;
    static final TalonFXConfiguration SHOOTER_MOTOR_CONFIG;
    static final TalonFXConfiguration HOOD_MOTOR_CONFIG;

    // System Check Currents

    private static final double NOMINAL_THRESHOLD;
    private static final double HOOD_CURRENT_AVERAGE;
    private static final double RIGHT_CURRENT_AVERAGE;
    private static final double SECOND_RIGHT_CURRENT_AVERAGE;
    private static final double LEFT_CURRENT_AVERAGE;
    private static final double SECOND_LEFT_CURRENT_AVERAGE;

    static final Current HOOD_MIN_NOMINAL_CURRENT;
    static final Current HOOD_MAX_NOMINAL_CURRENT;
    static final Current RIGHT_MIN_NOMINAL_CURRENT;
    static final Current RIGHT_MAX_NOMINAL_CURRENT;
    static final Current SECOND_RIGHT_MIN_NOMINAL_CURRENT;
    static final Current SECOND_RIGHT_MAX_NOMINAL_CURRENT;
    static final Current LEFT_MIN_NOMINAL_CURRENT;
    static final Current LEFT_MAX_NOMINAL_CURRENT;
    static final Current SECOND_LEFT_MIN_NOMINAL_CURRENT;
    static final Current SECOND_LEFT_MAX_NOMINAL_CURRENT;

    static {
        switch(Identity.getIdentity()) {
            case BEARODACTYL:
                SHOOTER_GEAR_RATIO = 36.0/30.0;
                HOOD_GEAR_RATIO = (164.0/10.0) * (50.0 / 9.0);
                SHOOTER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.22324)
                                        .withKI(0)
                                        .withKS(0.10623)
                                        .withKV(0.14749)
                                        .withKA(0.014308)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive)
                        ).withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_WHEEL_VELOCITY)
                                .withMotionMagicAcceleration(MAX_WHEEL_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000)
                        )
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(SHOOTER_GEAR_RATIO)
                        );
                HOOD_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(325.0)
                                        // .withKI(0)
                                        // .withKD(0)
                                        .withKS(0.1)
                                        .withKV(2.5)
                                        // .withKA(0)
                                        .withKG(0.2)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Brake)
                                .withInverted(InvertedValue.Clockwise_Positive)
                        ).withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_HOOD_VELOCITY)
                                .withMotionMagicAcceleration(MAX_HOOD_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000)
                        )
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(HOOD_GEAR_RATIO)
                        );
                NOMINAL_THRESHOLD = 0.12;
                HOOD_CURRENT_AVERAGE = 0.7341;
                RIGHT_CURRENT_AVERAGE = 2.4564;
                LEFT_CURRENT_AVERAGE = 7.4313;
                SECOND_LEFT_CURRENT_AVERAGE = 6.1334;

                HOOD_MIN_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE - (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                HOOD_MAX_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE + (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MIN_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE - (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MAX_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE + (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MIN_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE - (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MAX_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE + (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE - (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE + (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                // Bearodactyl doesn't have a second right shooter motor
                SECOND_RIGHT_CURRENT_AVERAGE = 0;
                SECOND_RIGHT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE - (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_RIGHT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE + (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                
                break;
            case SIMULATION:
            case HINDENBEARG_MK2:
            default:
                SHOOTER_GEAR_RATIO = 36.0 / 30.0;
                HOOD_GEAR_RATIO = (144.0 / 10.0) * (40.0 / 10.0) * (18.0 / 24.0);
                SHOOTER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.468754)
                                        .withKI(0)
                                        .withKS(0.09087)
                                        .withKV(0.14048)
                                        .withKA(0.012556)
                        ).withSlot1(
                                new Slot1Configs()
                                        .withKS(0.09087)
                                        .withKV(0.14048)
                                        .withKA(0.012556)

                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive)
                        ).withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_WHEEL_VELOCITY)
                                .withMotionMagicAcceleration(MAX_WHEEL_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000)
                        )
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(SHOOTER_GEAR_RATIO)
                        ).withAudio(new AudioConfigs()
                                .withAllowMusicDurDisable(true));
                HOOD_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(100.0)
                                        // .withKI(0)
                                        // .withKD(0)
                                        // .withKS(0.1)
                                        .withKV(3.0)
                                        // .withKA(0)
                                        .withKG(0.3)
                        ).withMotorOutput(new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Brake)
                                .withInverted(InvertedValue.CounterClockwise_Positive)
                        ).withMotionMagic(new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(MAX_HOOD_VELOCITY)
                                .withMotionMagicAcceleration(MAX_HOOD_ANGULAR_ACCELERATION)
                                .withMotionMagicJerk(5000)
                        )
                        .withFeedback(new FeedbackConfigs()
                                .withSensorToMechanismRatio(HOOD_GEAR_RATIO)
                        );
                
                NOMINAL_THRESHOLD = 0.12;
                HOOD_CURRENT_AVERAGE = 0.55;
                RIGHT_CURRENT_AVERAGE = 7.2;
                LEFT_CURRENT_AVERAGE = 6.7;
                SECOND_RIGHT_CURRENT_AVERAGE = 6.6;
                SECOND_LEFT_CURRENT_AVERAGE = 4.61;

                HOOD_MIN_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE - (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                HOOD_MAX_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE + (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MIN_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE - (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MAX_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE + (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MIN_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE - (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MAX_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE + (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE - (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE + (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_RIGHT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE - (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_RIGHT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE + (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                break;
        }
    }

    static Angle getAngleForDistance(Distance distance) {
        return getShooterSolution(distance).hoodAngle();
    }

    static AngularVelocity getVelocityForDistance(Distance distance) {
        return getShooterSolution(distance).velocity();
    }

    // Passing mode configuration (plug in values when determined)
    public static final Angle PASSING_HOOD_ANGLE = Degrees.of(45);
    public static final Angle PROTECTED_HOOD_ANGLE = Degrees.of(0.0);
    public static final AngularVelocity PASSING_DEFAULT_SHOOTER_VELOCITY = RotationsPerSecond.of(40.0);
    public static final AngularVelocity PROTECTED_SHOOTER_VELOCITY = RotationsPerSecond.of(0);

    public static final double PASSING_VELOCITY_SCALE = 5;

    public static final AngularVelocity MAX_PASSING_VELOCITY = RotationsPerSecond.of(60);
    public static final AngularVelocity PASSING_POACHING_SHOOTER_VELOCITY = RotationsPerSecond.of(45);
}