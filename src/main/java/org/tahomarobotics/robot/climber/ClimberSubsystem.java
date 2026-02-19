package org.tahomarobotics.robot.climber;

import com.ctre.phoenix6.hardware.TalonFX;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;

public class ClimberSubsystem extends AbstractSubsystem {



    TalonFX climberMotor = new TalonFX(RobotMap.CLIMBER_MOTOR);



    @Override
    public void subsystemPeriodic() {

    }
}
