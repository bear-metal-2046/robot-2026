package org.tahomarobotics.robot.climber;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

public class ClimberSubsystem extends AbstractSubsystem {

    TalonFX climberMotor = new TalonFX(RobotMap.CLIMBER_MOTOR);





    @Override
    public void subsystemPeriodic() {

    }
}
