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
package org.tahomarobotics.robot.climber;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilogram;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.sim.AbstractSimulation;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

public class ClimberSimulation extends AbstractSimulation {
    
    private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
    private static final Distance MIN_HEIGHT = Inches.of(0.0);
    private static final Distance MAX_HEIGHT = ClimberConstants.CLIMBER_HEIGHT;
    private static final Distance START_HEIGHT = Inches.of(0.0);
    private static final Mass MASS = Pounds.of(125.0);

    private final TalonFXSimState motorSimState;
    private final ElevatorSim climberSim;

    public ClimberSimulation(TalonFXSimState motorSimState) {
        super(ClimberSimulation.class.getSimpleName());
        this.motorSimState = motorSimState;
        this.motorSimState.Orientation = ClimberConstants.CLIMBER_INVERTED_VALUE == InvertedValue.Clockwise_Positive ?
                ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
        this.climberSim = new ElevatorSim(
                    MOTOR,
                    ClimberConstants.CLIMBER_GEAR_RATIO,
                    MASS.in(Kilogram),
                    ClimberConstants.SPOOL_RADIUS.in(Meters),
                    MIN_HEIGHT.in(Meters),
                    MAX_HEIGHT.in(Meters),
                    true,
                    START_HEIGHT.in(Meters)
            );

       
    }

    @Override
    public void simulationPeriodic(int subFrame) {
            motorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            double voltage = motorSimState.getMotorVoltage();

            climberSim.setInputVoltage(voltage);
            climberSim.update(Robot.defaultPeriodSecs);

            Angle motorAngle = Radians.of(climberSim.getPositionMeters() / ClimberConstants.SPOOL_RADIUS.in(Meters));
            AngularVelocity motorVelocity = RadiansPerSecond.of(climberSim.getVelocityMetersPerSecond()/ClimberConstants.SPOOL_RADIUS.in(Meters));

            motorSimState.setRawRotorPosition(motorAngle.times(ClimberConstants.CLIMBER_GEAR_RATIO));
            motorSimState.setRotorVelocity(motorVelocity.times(ClimberConstants.CLIMBER_GEAR_RATIO));
           
            Logger.recordOutput("Climber/SimPosition (Rev)", motorAngle.in(Rotations));
            Logger.recordOutput("Climber/SimPosition (Meters)", climberSim.getPositionMeters());
    }

}
