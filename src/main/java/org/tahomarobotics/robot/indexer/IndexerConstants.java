package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

public class IndexerConstants {
    static final double INDEXER_GEAR_RATIO = 36d / 12d;
    static final Voltage SET_VOLTAGE_DEFAULT = Volts.of(10);
    static final AngularVelocity SET_RPM_DEFAULT = RPM.of(600);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(10);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(50);
    static final String INDEXER_VOLTAGE_DASHBOARD_KEY = "Indexer Max Voltage";
    static final String INDEXER_RPM_DASHBOARD_KEY = "Indexer Max RPM";
    static final String INDEXER_RPM_TOGGLE_KEY = "Indexer RPM Control?";
    //static final String INDEXER_PERCENT_TOGGLE_KEY = "Indexer Percentage Control?";


    static final TalonFXConfiguration INDEXER_MOTOR_CONFIG = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                           .withKP(0.3)
                           .withKI(0)
                           .withKS(0)
                           .withKV(0)
                           .withKA(0)
                           .withKG(0)
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(50)
                    .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                    .withMotionMagicJerk(5000))
            .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
            .withFeedback(new FeedbackConfigs()
                    .withRotorToSensorRatio(INDEXER_GEAR_RATIO));
}
