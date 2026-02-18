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
import org.tahomarobotics.robot.util.InterpolatingLookupTable;
import edu.wpi.first.units.measure.*;
import static edu.wpi.first.units.Units.*;

public class ShooterConstants {
    public static final double SHOOTER_GEAR_RATIO = 30.0/36.0;
    public static final double HOOD_GEAR_RATIO = 170.0/10.0;

    public static final Voltage HOOD_ZERO_VOLTAGE = (Identity.getIdentity() == RobotIdentity.BETA_BOT) ? Volts.of(1) : Volts.of(-1); 
    public static final double HOOD_ZERO_WAIT_TIME_SEC = 0.15;
    public static final AngularVelocity HOOD_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(0.5);
    public static final Angle HOOD_ZERO_ANGLE = (Identity.getIdentity() == RobotIdentity.BETA_BOT) ? Degrees.of(25.6) : Degrees.of(-3.4);
    public static final Angle MIN_HOOD_ANGLE = Degrees.of(0);
    public static final Angle MID_HOOD_ANGLE = Degrees.of(20);
    public static final Angle MAX_HOOD_ANGLE = Degrees.of(24);

    public static final Distance SHOOTER_WHEEL_RADIUS = Inches.of(2);
    
    static final AngularVelocity MAX_WHEEL_VELOCITY = RotationsPerSecond.of(100);
    static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(30);
    static final AngularAcceleration MAX_WHEEL_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);

    static final AngularVelocity MAX_HOOD_VELOCITY = RotationsPerSecond.of(100);
    static final AngularAcceleration MAX_HOOD_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);


    static final TalonFXConfiguration createShooterMotorConfig = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0.13779)
                            .withKI(0)
                            .withKS(0.10797)
                            .withKV(0.098398)
                            .withKA(0.0063855)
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

    static final TalonFXConfiguration createHoodMotorConfig = new TalonFXConfiguration()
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
                    .withInverted(InvertedValue.Clockwise_Positive)
            ).withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(MAX_HOOD_VELOCITY)
                    .withMotionMagicAcceleration(MAX_HOOD_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000)
            )
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(HOOD_GEAR_RATIO)
            );

    private static double MeterPerSecondToRPS(double mps) {
        return mps / (2 * Math.PI * SHOOTER_WHEEL_RADIUS.in(Meters));
    }
    // Lookup table: distance (m) -> velocity (m/s), angle (deg), time of flight (s)
    private static final InterpolatingLookupTable SHOOTER_LOOKUP_TABLE = new InterpolatingLookupTable() {{
        addEntry(1.0, MeterPerSecondToRPS(6.390), 75.000, 1.087);
        addEntry(1.1, MeterPerSecondToRPS(6.391), 75.000, 1.088);
        addEntry(1.2, MeterPerSecondToRPS(6.393), 75.000, 1.088);
        addEntry(1.3, MeterPerSecondToRPS(6.395), 75.000, 1.088);
        addEntry(1.4, MeterPerSecondToRPS(6.397), 75.000, 1.089);
        addEntry(1.5, MeterPerSecondToRPS(6.398), 75.000, 1.089);
        addEntry(1.6, MeterPerSecondToRPS(6.400), 75.000, 1.090);
        addEntry(1.7, MeterPerSecondToRPS(6.416), 74.515, 1.090);
        addEntry(1.8, MeterPerSecondToRPS(6.444), 73.639, 1.091);
        addEntry(1.9, MeterPerSecondToRPS(6.474), 72.769, 1.091);
        addEntry(2.0, MeterPerSecondToRPS(6.505), 71.906, 1.092);
        addEntry(2.1, MeterPerSecondToRPS(6.538), 71.048, 1.092);
        addEntry(2.2, MeterPerSecondToRPS(6.572), 70.197, 1.093);
        addEntry(2.3, MeterPerSecondToRPS(6.608), 69.355, 1.093);
        addEntry(2.4, MeterPerSecondToRPS(6.646), 68.519, 1.094);
        addEntry(2.5, MeterPerSecondToRPS(6.685), 67.689, 1.095);
        addEntry(2.6, MeterPerSecondToRPS(6.726), 66.868, 1.095);
        addEntry(2.7, MeterPerSecondToRPS(6.768), 66.054, 1.096);
        addEntry(2.8, MeterPerSecondToRPS(6.811), 65.249, 1.096);
        addEntry(2.9, MeterPerSecondToRPS(6.856), 64.452, 1.097);
        addEntry(3.0, MeterPerSecondToRPS(6.903), 63.664, 1.097);
        addEntry(3.1, MeterPerSecondToRPS(6.951), 62.882, 1.098);
        addEntry(3.2, MeterPerSecondToRPS(7.000), 62.112, 1.099);
        addEntry(3.3, MeterPerSecondToRPS(7.051), 61.349, 1.099);
        addEntry(3.4, MeterPerSecondToRPS(7.103), 60.595, 1.100);
        addEntry(3.5, MeterPerSecondToRPS(7.157), 59.850, 1.100);
        addEntry(3.6, MeterPerSecondToRPS(7.212), 59.114, 1.101);
        addEntry(3.7, MeterPerSecondToRPS(7.268), 58.387, 1.102);
        addEntry(3.8, MeterPerSecondToRPS(7.326), 57.669, 1.102);
        addEntry(3.9, MeterPerSecondToRPS(7.385), 56.961, 1.103);
        addEntry(4.0, MeterPerSecondToRPS(7.445), 56.262, 1.104);
        addEntry(4.1, MeterPerSecondToRPS(7.507), 55.564, 1.104);
        addEntry(4.2, MeterPerSecondToRPS(7.570), 54.889, 1.105);
        addEntry(4.3, MeterPerSecondToRPS(7.634), 54.216, 1.105);
        addEntry(4.4, MeterPerSecondToRPS(7.699), 53.554, 1.106);
        addEntry(4.5, MeterPerSecondToRPS(7.766), 52.902, 1.107);
        addEntry(4.6, MeterPerSecondToRPS(7.834), 52.258, 1.107);
        addEntry(4.7, MeterPerSecondToRPS(7.903), 51.620, 1.108);
        addEntry(4.8, MeterPerSecondToRPS(7.974), 50.994, 1.109);
        addEntry(4.9, MeterPerSecondToRPS(8.045), 50.376, 1.109);
        addEntry(5.0, MeterPerSecondToRPS(8.118), 49.768, 1.110);
    }};

    record ShooterSolution(AngularVelocity velocity, Angle hoodAngle, Time timeOfFlight) {}

    static ShooterSolution getShooterSolution(Distance distance) {
        double[] lookupValues = SHOOTER_LOOKUP_TABLE.get(distance.in(Meters));
        return new ShooterSolution(
                RevolutionsPerSecond.of(lookupValues[0]),
                Degrees.of(lookupValues[1]),
                Seconds.of(lookupValues[2])
        );
    }
}