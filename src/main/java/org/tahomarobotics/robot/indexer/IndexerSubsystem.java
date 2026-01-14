package org.tahomarobotics.robot.indexer;

import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class IndexerSubsystem extends AbstractSubsystem {
    private static final TalonFX indexerMotor = new TalonFX(RobotMap.INDEXER_MOTOR);
    private static final VoltageOut voltControl = new VoltageOut(0);

    IndexerSubsystem() {
        SmartDashboard.putNumber("Indexer Maximum Voltage (0v-12v)", 4);
    }

    @Override
    public void subsystemPeriodic() {

    }

    public void setPercentageOutput(double percentageOutput) {
        indexerMotor.setControl(voltControl.withOutput(percentageOutput * SmartDashboard.getNumber("Indexer Maximum Voltage (0v-12v)", percentageOutput)));
    }
}
