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
import org.tahomarobotics.robot.util.Identity.RobotIdentity;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.units.measure.*;
import org.tahomarobotics.robot.util.InterpolatingLookupTable;

import static edu.wpi.first.units.Units.*;

public class ShooterConstants {
    public static final double HOOD_GEAR_RATIO;

    public static final Voltage HOOD_ZERO_VOLTAGE = Volts.of(-1);
    public static final double HOOD_ZERO_WAIT_TIME_SEC = 0.15;
    public static final AngularVelocity HOOD_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(0.5);
    public static final Angle HOOD_ZERO_ANGLE = (Identity.getIdentity() == RobotIdentity.COMP_BOT_B) ? Degrees.of(-3.4) : Degrees.of(-10);
    public static final Angle MIN_HOOD_ANGLE = Degrees.of(-8);
    public static final Angle MID_HOOD_ANGLE = Degrees.of(20);
    public static final Angle MAX_HOOD_ANGLE = Degrees.of(50);

    public static final Distance SHOOTER_WHEEL_RADIUS = Inches.of(2);
    static final AngularVelocity MAX_WHEEL_VELOCITY = RotationsPerSecond.of(100);
    static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(30);
    static final AngularAcceleration MAX_WHEEL_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(60);

    static final AngularVelocity MAX_HOOD_VELOCITY = RotationsPerSecond.of(100);
    static final AngularAcceleration MAX_HOOD_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);

    private static final InterpolatingDoubleTreeMap SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES = new InterpolatingDoubleTreeMap();

    static {
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(3.966, 13.0);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(4.993, 14.5);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(5.934, 16.0);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(6.912, 17.0);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(7.913, 18.0);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(8.984, 19.5);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(9.896, 20.75);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(10.964, 21.0);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(12.027, 22.5);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(12.994, 23.5);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(14.021, 25.5);
        SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.put(16.420, 26.0);
    }

    private static final InterpolatingLookupTable SHOOTER_LOOKUP_TABLE =
            new InterpolatingLookupTable() {{
                // addEntry(10, 60, 10);
                // addEntry(3,50, 2.5);
                // addEntry(11, 60, 15);
                // addEntry(9, 55, 15);
                // addEntry(6, 55, 5);
                // addEntry(4, 50, 2.5);
                // addEntry(6.884, 55, 7.9);
                addEntry(4.229, 45, 10);
                addEntry(6.942, 50, 15);
                addEntry(8.681, 52, 18);
                addEntry(9.786, 54.221, 18);
                addEntry(10.641, 55.746, 18);
                addEntry(11.499, 51.651, 24);
                addEntry(11.553, 50, 25);
                addEntry(12.216, 55, 30);
            }};

    public record ShooterSolution(
            AngularVelocity velocity,
            Angle hoodAngle
    ) {}
    /* static ShooterSolution getShooterSolution(Distance distance) {
        double[] values = SHOOTER_LOOKUP_TABLE.get(distance.in(Feet));

        return new ShooterSolution(
                RotationsPerSecond.of(values[0]), // column 0 = RPS
                Degrees.of(values[1])          // column 1 = degrees
        );
    } */
   static ShooterSolution getShooterSolution(Distance distance) {
        double value = SHOOTER_LOOKUP_TREE_MAP_FEET_TO_DEGREES.get(distance.in(Feet));
        Angle angle = Degrees.of(value);
        AngularVelocity velocity = RotationsPerSecond.of(1.252 * distance.in(Feet) + 39.705);

        return new ShooterSolution(
                velocity,
                angle
        );
   }

    public static final double SHOOTER_GEAR_RATIO;
    static final TalonFXConfiguration SHOOTER_MOTOR_CONFIG;
    static final TalonFXConfiguration HOOD_MOTOR_CONFIG;

    static {
        if (Identity.getIdentity() == RobotIdentity.COMP_BOT_B) {
                SHOOTER_GEAR_RATIO = 30.0/36.0;
                HOOD_GEAR_RATIO = 150.0/10.0;
                SHOOTER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.1845)
                                        .withKI(0)
                                        .withKS(0.015717)
                                        .withKV(0.098571)
                                        .withKA(0.012939)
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
                                        .withKP(135.0)
                                        .withKI(0)
                                        .withKD(4.0)
                                        //     .withKS(0.1)
                                        .withKV(2.5)
                                        .withKA(0)
                                        .withKG(0.6)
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
        } else {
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
        }
    }

    static Angle getAngleForDistance(Distance distance) {
        return getShooterSolution(distance).hoodAngle();
    }

    static AngularVelocity getVelocityForDistance(Distance distance) {
        return getShooterSolution(distance).velocity();
    }

}