package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class CollectorSubsystem extends AbstractSubsystem {
    private static final TalonFX collectorMotor = new TalonFX(RobotMap.COLLECTOR_MOTOR);
    private static final VoltageOut voltControl = new VoltageOut(0);

    CollectorSubsystem() {
        SmartDashboard.putNumber("Collector Maximum Voltage (0v-12v)", 4);
        MotorOutputConfigs motorConfigs = new MotorOutputConfigs();
        motorConfigs.Inverted = InvertedValue.Clockwise_Positive;
        collectorMotor.getConfigurator().apply(motorConfigs);

    }

    @Override
    public void subsystemPeriodic() {

    }

    public void setPercentageOutput(double percentageOutput) {
        collectorMotor.setControl(voltControl.withOutput(percentageOutput * SmartDashboard.getNumber("Collector Maximum Voltage (0v-12v)", 6)));
    }
}
