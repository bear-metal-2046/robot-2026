package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

public class CollectorConstants {
    static final double COLLECTOR_GEAR_RATIO = 18d / 12d;
    //TODO: decide on actual speeds for collecting and ejecting
    static final AngularVelocity COLLECTING_SPEED = RotationsPerSecond.of(0);
    static final AngularVelocity EJECTING_SPEED = RotationsPerSecond.of(0);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(100);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);

    public enum RollerState {
        EJECTING(),
        IDLE(),
        COLLECTING()
    }


    static final TalonFXConfiguration COLLECTOR_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0)
                            .withKI(0)
                            .withKS(0)
                            .withKV(0)
                            .withKA(0)
                            .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    //TODO: Clockwise_Positive is a placeholder, find the real direction
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                    .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(COLLECTOR_GEAR_RATIO));
}