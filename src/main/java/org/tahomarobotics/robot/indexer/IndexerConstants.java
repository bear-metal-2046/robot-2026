package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;

public class IndexerConstants {
    //TODO change gear ratio to current
    static final double INDEXER_GEAR_RATIO = (18.0/24.0) * (54.0/18.0);

    public static final Distance INDEXER_WHEEL_RADIUS = Inches.of(1.1);

    static final AngularVelocity INDEX_SPEED = RotationsPerSecond.of(60);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(200);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(100);

    static final TalonFXConfiguration INDEXER_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                           .withKP(0.051323)
                           .withKI(0)
                           .withKS(0.32201)
                           .withKV(0.12113)
                           .withKA(0.0022621)
                           .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(INDEXER_GEAR_RATIO));
}
