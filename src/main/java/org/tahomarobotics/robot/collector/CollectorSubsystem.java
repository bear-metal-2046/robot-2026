package org.tahomarobotics.robot.collector;

import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.Units.Volts;

public class CollectorSubsystem extends AbstractSubsystem {
    private static final TalonFX collectorMotor = new TalonFX(RobotMap.COLLECTOR_MOTOR);
    private static final VoltageOut voltControl = new VoltageOut(0);

    CollectorSubsystem() {

    }

    @Override
    public void subsystemPeriodic() {

    }

    public void setVoltage(Volts volts) {
        collectorMotor.setControl(voltControl.withOutput(volts));
    }
}
