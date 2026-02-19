package org.tahomarobotics.robot.climber;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

public class ClimberConstants {
    // TODO: Replace placeholder constants
    static final AngularVelocity CLIMBER_MAX_ANGLE_VELOCITY = RotationsPerSecond.of(100);
    static final AngularAcceleration CLIMBER_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);
    static final double CLIMBER_GEAR_RATIO = 120d / 80d;

    static final TalonFXConfiguration CLIMBER_MOTOR_CONFIG = new TalonFXConfiguration()
        .withSlot0(new Slot0Configs()
            .withKP(0)
            .withKI(0)
            .withKD(0)
            .withKS(0)
            .withKV(0)
            .withKA(0)
            .withKG(0))
        .withMotorOutput(new MotorOutputConfigs()
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.Clockwise_Positive))
        .withMotionMagic(new MotionMagicConfigs()
            .withMotionMagicCruiseVelocity(CLIMBER_MAX_ANGLE_VELOCITY)
            .withMotionMagicAcceleration(CLIMBER_MAX_ANGULAR_ACCELERATION)
            .withMotionMagicJerk(5000))
        .withAudio(new AudioConfigs()
            .withBeepOnBoot(true)
            .withBeepOnConfig(true))
        .withFeedback(new FeedbackConfigs()
            .withSensorToMechanismRatio(CLIMBER_GEAR_RATIO));
}
