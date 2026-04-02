/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot.collector;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Consumer;
import org.tahomarobotics.robot.sim.AbstractSimulation;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class CollectorSimulation extends AbstractSimulation {

    private static final double SIM_PERIOD_SECONDS = 0.02;

    private static final DCMotor ROLLER_MOTOR = DCMotor.getKrakenX60(1);
    private static final Distance ROLLER_RADIUS = Inches.of(1.625).div(2);
    private static final double ROLLER_MOI = 0.001;

    private static final DCMotor PIVOT_MOTOR = DCMotor.getKrakenX44(2);
    private static final Distance ARM_LENGTH = Inches.of(7.9);
    private static final Angle MIN_PIVOT_ANGLE = Degrees.of(-5d);
    private static final Angle MAX_PIVOT_ANGLE = Degrees.of(125.0);
    private static final Mass COLLECTOR_MASS = Pounds.of(7.303);

    private final TalonFXSimState leftRollerMotorSimState;
    private final TalonFXSimState rightRollerMotorSimState;
    private final TalonFXSimState leftPivotMotorSimState;
    private final TalonFXSimState rightPivotMotorSimState;

    private final DCMotorSim motorSim;
    private final SingleJointedArmSim pivotSim;

    private Consumer<LinearVelocity> collectorVelocityConsumer;
    private Consumer<Angle> collectorPositionConsumer;

    private Angle collectorAngle = Degrees.of(0);

    public CollectorSimulation(
        TalonFXSimState leftRollerMotorSimState,
        TalonFXSimState rightRollerMotorSimState,
        TalonFXSimState leftPivotMotorSimState,
        TalonFXSimState rightPivotMotorSimState) {
        super(CollectorSimulation.class.getSimpleName());

        // setup roller motor simulation
        this.leftRollerMotorSimState = leftRollerMotorSimState;
        this.leftRollerMotorSimState.Orientation = ChassisReference.Clockwise_Positive;
        this.rightRollerMotorSimState = rightRollerMotorSimState;
        this.rightRollerMotorSimState.Orientation = ChassisReference.CounterClockwise_Positive;
        
        this.motorSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                    ROLLER_MOTOR, 
                    ROLLER_MOI, 
                    CollectorConstants.ROLLER_GEAR_RATIO),
                ROLLER_MOTOR);

        // setup pivot motor simulation
        this.leftPivotMotorSimState = leftPivotMotorSimState;
        this.leftPivotMotorSimState.Orientation = ChassisReference.CounterClockwise_Positive;
        this.rightPivotMotorSimState = rightPivotMotorSimState;
        this.rightPivotMotorSimState.Orientation = ChassisReference.Clockwise_Positive;
        
        pivotSim = new SingleJointedArmSim(
            PIVOT_MOTOR,
            CollectorConstants.PIVOT_GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(
                ARM_LENGTH.in(Meters), 
                COLLECTOR_MASS.in(Kilograms)),
            ARM_LENGTH.in(Meters),
            MIN_PIVOT_ANGLE.in(Radians),
            MAX_PIVOT_ANGLE.in(Radians),
            true,
            MAX_PIVOT_ANGLE.in(Radians)
        );
    }

    public void setCollectorVelocityConsumer(Consumer<LinearVelocity> collectorVelocityConsumer) {
        assert (this.collectorVelocityConsumer == null);
        this.collectorVelocityConsumer = collectorVelocityConsumer;
    }

    public void setCollectorPositionConsumer(Consumer<Angle> collectorPositionConsumer) {
        assert (this.collectorPositionConsumer == null);
        this.collectorPositionConsumer = collectorPositionConsumer;
    }

    public Angle getCollectorAngle() {
        return collectorAngle;
    }

    /**
     * Called periodically during simulation at 500Hz divided into 10 sub-frames.
     * If 50Hz is needed, just use every 10th sub-frame at frame 0.
     * 
     * @param subFrame
     */
    public void simulationPeriodic(int subFrame) {

        // downsample to 50Hz
        if (subFrame != 0) {
            return;
        }


        // update collector roller simulation
        leftRollerMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        rightRollerMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double motorVoltage = rightRollerMotorSimState.getMotorVoltageMeasure().in(Volts);

        motorSim.setInputVoltage(motorVoltage);
        motorSim.update(SIM_PERIOD_SECONDS);

        double angularVelocityRadPerSec = motorSim.getAngularVelocity().in(RadiansPerSecond);
        double angularPositionRad = motorSim.getAngularPosition().in(Radians);

        leftRollerMotorSimState
                .setRawRotorPosition(Radians.of(angularPositionRad * CollectorConstants.ROLLER_GEAR_RATIO));
        leftRollerMotorSimState
                .setRotorVelocity(RadiansPerSecond.of(angularVelocityRadPerSec * CollectorConstants.ROLLER_GEAR_RATIO));

        rightRollerMotorSimState
                .setRawRotorPosition(Radians.of(angularPositionRad * CollectorConstants.ROLLER_GEAR_RATIO));
        rightRollerMotorSimState
                .setRotorVelocity(RadiansPerSecond.of(angularVelocityRadPerSec * CollectorConstants.ROLLER_GEAR_RATIO));

        if (collectorVelocityConsumer != null) {
            double linearVelocityMps = angularVelocityRadPerSec * ROLLER_RADIUS.in(Meters);
            collectorVelocityConsumer.accept(MetersPerSecond.of(linearVelocityMps));
        }


        // update collector pivot simulation
        leftPivotMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        rightPivotMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double pivotMotorVoltage = rightPivotMotorSimState.getMotorVoltageMeasure().in(Volts);

        pivotSim.setInputVoltage(pivotMotorVoltage);
        pivotSim.update(SIM_PERIOD_SECONDS);

        double pivotAngularVelocityRadPerSec = pivotSim.getVelocityRadPerSec();
        double pivotAngularPositionRad = pivotSim.getAngleRads();

        leftPivotMotorSimState.setRawRotorPosition(
            Radians.of(pivotAngularPositionRad * CollectorConstants.PIVOT_GEAR_RATIO));
        leftPivotMotorSimState.setRotorVelocity(
            RadiansPerSecond.of(pivotAngularVelocityRadPerSec * CollectorConstants.PIVOT_GEAR_RATIO));
        rightPivotMotorSimState.setRawRotorPosition(
            Radians.of(pivotAngularPositionRad * CollectorConstants.PIVOT_GEAR_RATIO));
        rightPivotMotorSimState.setRotorVelocity(
            RadiansPerSecond.of(pivotAngularVelocityRadPerSec * CollectorConstants.PIVOT_GEAR_RATIO));

        collectorAngle = Radians.of(pivotAngularPositionRad);

        if (collectorPositionConsumer != null) {
            collectorPositionConsumer.accept(collectorAngle);
        }
    }
}
