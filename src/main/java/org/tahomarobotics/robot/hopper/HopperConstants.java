package org.tahomarobotics.robot.hopper;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

public class HopperConstants {
    //TODO: change gear rato later
    static final double HOPPER_GEAR_RATIO = (20.0/18.0) * (18.0/12.0);
    static final AngularVelocity SET_ANGULAR_VELOCITY_DEFAULT = RotationsPerSecond.of(30);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(10);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);
    static final String HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY = "Hopper Max Rotations Per Second";


    static final TalonFXConfiguration HOPPER_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            .withKP(0.2)
                            .withKI(0)
                            .withKS(0)
                            .withKV(0.12762)
                            .withKA(0.0067604)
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
                    .withRotorToSensorRatio(HOPPER_GEAR_RATIO));
}