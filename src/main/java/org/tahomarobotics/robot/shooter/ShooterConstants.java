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
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Translation2d;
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
        case HINDENBEARG_MK2 -> Degrees.of(-7);
        case BEARODACTYL, SIMULATION -> Degrees.of(-8);
    };
    public static final Angle MID_HOOD_ANGLE = Degrees.of(20);
    public static final Angle MAX_HOOD_ANGLE = switch(Identity.getIdentity()) {
        case HINDENBEARG_MK2 -> Degrees.of(29);
        case BEARODACTYL, SIMULATION -> Degrees.of(50);
    };

    public static final Angle HOOD_BACKWARDS_ANGLE = MIN_HOOD_ANGLE;

    public static final Distance SHOOTER_WHEEL_RADIUS = Inches.of(2);
    static final AngularVelocity MAX_WHEEL_VELOCITY = RotationsPerSecond.of(100);
    static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(45);
    static final AngularAcceleration MAX_WHEEL_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(60);

    static final AngularVelocity MAX_HOOD_VELOCITY = RotationsPerSecond.of(100);
    static final AngularAcceleration MAX_HOOD_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);

    private static final InterpolatingDoubleTreeMap SHOOTER_TREE_MAP_FEET_TO_DEGREES = new InterpolatingDoubleTreeMap();

    static {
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
        // SHOOTER_TREE_MAP_FEET_TO_DEGREES.put(17.069, 30.0);
    }

    public record ShooterSolution(
            AngularVelocity velocity,
            Angle hoodAngle
    ) {}

   static ShooterSolution getShooterSolution(Distance distance) {
        double value = SHOOTER_TREE_MAP_FEET_TO_DEGREES.get(distance.in(Feet));
        Angle angle = Degrees.of(value);
        AngularVelocity velocity = RotationsPerSecond.of(1.252 * distance.in(Feet) + 39.705);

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
            case HINDENBEARG_MK2:
                SHOOTER_GEAR_RATIO = 36.0 / 30.0;
                HOOD_GEAR_RATIO = (144.0 / 10.0) * (40.0 / 10.0) * (18.0 / 24.0);
                SHOOTER_MOTOR_CONFIG = new TalonFXConfiguration()
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(0.048754)
                                        .withKI(0)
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
                        );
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
                
                // TODO: Add shooter nominal current averages for Hindenbearg

                NOMINAL_THRESHOLD = 0.12;
                HOOD_CURRENT_AVERAGE = 0.7341;
                RIGHT_CURRENT_AVERAGE = 2.4564;
                SECOND_RIGHT_CURRENT_AVERAGE = 0;
                LEFT_CURRENT_AVERAGE = 7.4313;
                SECOND_LEFT_CURRENT_AVERAGE = 6.1334;

                HOOD_MIN_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE - (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                HOOD_MAX_NOMINAL_CURRENT = Amps.of(HOOD_CURRENT_AVERAGE + (HOOD_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MIN_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE - (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                RIGHT_MAX_NOMINAL_CURRENT = Amps.of(RIGHT_CURRENT_AVERAGE + (RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_RIGHT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE - (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_RIGHT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_RIGHT_CURRENT_AVERAGE + (SECOND_RIGHT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MIN_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE - (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                LEFT_MAX_NOMINAL_CURRENT = Amps.of(LEFT_CURRENT_AVERAGE + (LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MIN_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE - (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                SECOND_LEFT_MAX_NOMINAL_CURRENT = Amps.of(SECOND_LEFT_CURRENT_AVERAGE + (SECOND_LEFT_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                
                break;

        case BEARODACTYL:
        case SIMULATION:
            default: {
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
            }
        }
}

    static Angle getAngleForDistance(Distance distance) {
        return getShooterSolution(distance).hoodAngle();
    }

    static AngularVelocity getVelocityForDistance(Distance distance) {
        return getShooterSolution(distance).velocity();
    }




    public static final Distance BLUE_TRENCH_LINE_X = Meters.of(5.25);
    public static final Distance RED_TRENCH_LINE_X = Meters.of(11.25);

    public static final RectangleWithCorners BLUE_LEFT_TRENCH = new RectangleWithCorners(
            new Translation2d(3.75, 0.0), new Translation2d(5.5, 2.0));
    public static final RectangleWithCorners BLUE_RIGHT_TRENCH = new RectangleWithCorners(
            new Translation2d(3.75, 6.0), new Translation2d(5.5, 8.0));
    public static final RectangleWithCorners RED_LEFT_TRENCH = new RectangleWithCorners(
            new Translation2d(11, 0.0), new Translation2d(12.75, 2.0));
    public static final RectangleWithCorners RED_RIGHT_TRENCH = new RectangleWithCorners(
            new Translation2d(11, 6.0), new Translation2d(12.75, 8.0));

    public static final double TRENCH_EXPAND_VELOCITY_THRESHOLD = 2.5; // m/s - minimum speed to start expanding
    public static final double TRENCH_EXPAND_SCALE = 0.3; // meters expansion per m/s of velocity

    public record RectangleWithCorners(Translation2d ll, Translation2d ur) {
        public Rectangle2d rect() {
            return new Rectangle2d(ll, ur);
        }

        public RectangleWithCorners expand(double amount) {
            return new RectangleWithCorners(
                    new Translation2d(ll.getX() - amount, ll.getY() - amount),
                    new Translation2d(ur.getX() + amount, ur.getY() + amount));
        }

        public boolean contains(Translation2d point) {
            return rect().contains(point);
        }
    }

    // Passing mode configuration (plug in values when determined)
    public static final Angle PASSING_HOOD_ANGLE = MAX_HOOD_ANGLE.minus(Degrees.of(5));
    public static final Angle PROTECTED_HOOD_ANGLE = Degrees.of(0.0);
    public static final AngularVelocity PASSING_DEFAULT_SHOOTER_VELOCITY = RotationsPerSecond.of(40.0);
    public static final AngularVelocity PROTECTED_SHOOTER_VELOCITY = RotationsPerSecond.of(0);

    public static final double PASSING_VELOCITY_SCALE = 5;
}