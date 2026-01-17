package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Inches;

public class IndexerConstants {
    static final double INDEXER_GEAR_RATIO = 36d / 12d;

    public static final Distance INDEXER_WHEEL_RADIUS = Inches.of(1.1);

    static final Voltage SET_VOLTAGE_DEFAULT = Volts.of(10);
    static final AngularVelocity INDEX_SPEED = RotationsPerSecond.of(60);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(200);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(100);
    //static final String INDEXER_PERCENT_TOGGLE_KEY = "Indexer Percentage Control?";


    static final TalonFXConfiguration INDEXER_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                           .withKP(0.38843)
                           .withKI(0)
                           .withKS(0.11587)
                           .withKV(0.12201)
                           .withKA(0.0053128)
                           .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(INDEXER_GEAR_RATIO));
}
