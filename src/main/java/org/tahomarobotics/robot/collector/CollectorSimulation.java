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

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Consumer;

import org.tahomarobotics.robot.sim.AbstractSimulation;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class CollectorSimulation extends AbstractSimulation {

    private static final double SIM_PERIOD_SECONDS = 0.02;
    private static final Distance ROLLER_RADIUS = Inches.of(1.625).div(2);
    private static final double ROLLER_MOI = 0.001;

    private final TalonFXSimState collectorMotorSimState;
    private final DCMotorSim motorSim;

    private Consumer<LinearVelocity> collectorVelocityConsumer;

    public CollectorSimulation(TalonFXSimState collectorMotorSimState) {
        super(CollectorSimulation.class.getSimpleName());
        this.collectorMotorSimState = collectorMotorSimState;
        this.collectorMotorSimState.Orientation = ChassisReference.Clockwise_Positive;

        DCMotor motor = DCMotor.getKrakenX60(1);
        this.motorSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(motor, ROLLER_MOI, 1.0 / CollectorConstants.COLLECTOR_GEAR_RATIO),
                motor);
    }

    public void setCollectorVelocityConsumer(Consumer<LinearVelocity> collectorVelocityConsumer) {
        assert (this.collectorVelocityConsumer == null);
        this.collectorVelocityConsumer = collectorVelocityConsumer;
    }

    /**
     * Called periodically during simulation at 500Hz divided into 10 sub-frames.
     * If 50Hz is needed, just use every 10th sub-frame at frame 0.
     * @param subFrame
     */
    public void simulationPeriodic(int subFrame) {

        // downsample to 50Hz
        if (subFrame != 0) {
            return;
        }

        collectorMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double motorVoltage = collectorMotorSimState.getMotorVoltageMeasure().in(Volts);

        motorSim.setInputVoltage(motorVoltage);
        motorSim.update(SIM_PERIOD_SECONDS);

        double angularVelocityRadPerSec = motorSim.getAngularVelocity().in(RadiansPerSecond);
        double angularPositionRad = motorSim.getAngularPosition().in(Radians);

        collectorMotorSimState.addRotorPosition(Radians.of(angularPositionRad * CollectorConstants.COLLECTOR_GEAR_RATIO));
        collectorMotorSimState.setRotorVelocity(RadiansPerSecond.of(angularVelocityRadPerSec * CollectorConstants.COLLECTOR_GEAR_RATIO));

        if (collectorVelocityConsumer != null) {
            double linearVelocityMps = angularVelocityRadPerSec * ROLLER_RADIUS.in(Meters);
            collectorVelocityConsumer.accept(MetersPerSecond.of(linearVelocityMps));
        }
    }
}
