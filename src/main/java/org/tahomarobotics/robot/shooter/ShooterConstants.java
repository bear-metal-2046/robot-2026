package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;

public class ShooterConstants {
    public static final double SHOOTER_GEAR_RATIO = 30.0/36.0;

    public static final Distance SHOOTER_WHEEL_RADIUS = Inches.of(2);
    static final AngularVelocity FIRING_VELOCITY = RotationsPerSecond.of(60);
    static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(200);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(1000);
    static final String SHOOTER_VOLTAGE_DASHBOARD_KEY = "Shooter Max Voltage";
    public static final String SHOOTER_RPS_DASHBOARD_KEY = "Shooter RPS";

    static final TalonFXConfiguration createShooterMotorConfig = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0.58115)
                            .withKI(0)
                            .withKS(0.14734)
                            .withKV(0.10327)
                            .withKA(0.0090763)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake)
                    .withInverted(InvertedValue.Clockwise_Positive)
            ).withMotionMagic(new MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(MAX_VELOCITY)
                .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                .withMotionMagicJerk(5000)
            )
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(SHOOTER_GEAR_RATIO)
            );

}
