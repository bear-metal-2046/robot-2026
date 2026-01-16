package org.tahomarobotics.robot.shooter;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.RPM;

public class ShooterConstants {
    public static final double SHOOTER_GEAR_RATIO = 2/1;
    static final AngularVelocity SET_RPM_DEFAULT = RPM.of(3200);
    static final String SHOOTER_VOLTAGE_DASHBOARD_KEY = "Shooter Max Voltage";
    static final String SHOOTER_RPM_DASHBOARD_KEY = "Shooter Max RPM";
    static final String SHOOTER_RPM_TOGGLE_KEY = "Shooter RPM Control?";

    static final TalonFXConfiguration createShooterMotorConfig = new TalonFXConfiguration()
            .withSlot0(
                    new Slot0Configs()
                            //          .withKP()
                            //          .withKI()
                            //          .withKS()
                            //          .withKV()
                            //          .withKA()
                            //          .withKG()
            ).withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake)
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withFeedback(new FeedbackConfigs()
                    .withSensorToMechanismRatio(SHOOTER_GEAR_RATIO)
            );

}
