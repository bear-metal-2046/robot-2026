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
package org.tahomarobotics.robot.shooter;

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

public class ShooterSimulation extends AbstractSimulation{

    private static final double SIM_PERIOD_SECONDS = 0.02;
    private static final double ROLLER_MOI = 0.001;

    private static final DCMotor HOOD_MOTOR = DCMotor.getKrakenX44(1);
    private static final Distance HOOD_ARM_LENGTH = Inches.of(8.697);
    private static final Angle MIN_HOOD_ANGLE = Degrees.of(-3.4);
    private static final Angle MAX_HOOD_ANGLE = Degrees.of(25.6);
    private static final Mass HOOD_MASS = Pounds.of(4.695);

    // Note: Center of mass is horizontal plane from pivot 6.62 degrees from arm bottom surface.
    // The bottom surface ranges fro -10 to 19 degrees, therefore the min = -3.4 deg, max = 25.6 deg

    private final TalonFXSimState wheelSimState;
    private final DCMotorSim wheelMotorSim;

    private final TalonFXSimState hoodMotorSimState;
    private final SingleJointedArmSim hoodSim;

    private Consumer<LinearVelocity> wheelVelocityConsumer;
    private Consumer<Angle> hoodPositionConsumer;

    public ShooterSimulation(TalonFXSimState wheelSimState, TalonFXSimState hoodMotorSimState) {
        super(ShooterSimulation.class.getSimpleName());
        this.wheelSimState = wheelSimState;
        this.wheelSimState.Orientation = ChassisReference.CounterClockwise_Positive;

        DCMotor motor = DCMotor.getKrakenX60(3);
        this.wheelMotorSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(motor, ROLLER_MOI, ShooterConstants.SHOOTER_GEAR_RATIO),
                motor);


        // setup hood motor simulation
        this.hoodMotorSimState = hoodMotorSimState;
        this.hoodMotorSimState.Orientation = ChassisReference.Clockwise_Positive;
        
        hoodSim = new SingleJointedArmSim(
            HOOD_MOTOR,
            ShooterConstants.HOOD_GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(
                HOOD_ARM_LENGTH.in(Meters), 
                HOOD_MASS.in(Kilograms)),
            HOOD_ARM_LENGTH.in(Meters),
            MIN_HOOD_ANGLE.in(Radians),
            MAX_HOOD_ANGLE.in(Radians),
            true,
            MIN_HOOD_ANGLE.in(Radians)
        );
    }

    public void setWheelVelocityConsumer(Consumer<LinearVelocity> wheelVelocityConsumer) {
        assert (this.wheelVelocityConsumer == null);
        this.wheelVelocityConsumer = wheelVelocityConsumer;
    }

    public void setHoodPositionConsumer(Consumer<Angle> hoodPositionConsumer) {
        assert (this.hoodPositionConsumer == null);
        this.hoodPositionConsumer = hoodPositionConsumer;
    }
    /**
     * Called periodically during simulation at 500Hz divided into 10 sub-frames.
     * If 50Hz is needed, just use every 10th sub-frame at frame 0.
     * @param subFrame
     * @param Meters 
     */
    @Override
    public void simulationPeriodic(int subFrame) {

        // downsample to 50Hz
        if (subFrame != 0) {
            return;
        }

        // shooter wheel simulation
        wheelSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double motorVoltage = wheelSimState.getMotorVoltageMeasure().in(Volts);

        wheelMotorSim.setInputVoltage(motorVoltage);
        wheelMotorSim.update(SIM_PERIOD_SECONDS);

        double angularVelocityRadPerSec = wheelMotorSim.getAngularVelocity().in(RadiansPerSecond);
        double angularPositionRad = wheelMotorSim.getAngularPosition().in(Radians);

        wheelSimState.setRawRotorPosition(Radians.of(angularPositionRad * ShooterConstants.SHOOTER_GEAR_RATIO));
        wheelSimState.setRotorVelocity(RadiansPerSecond.of(angularVelocityRadPerSec * ShooterConstants.SHOOTER_GEAR_RATIO));

        if (wheelVelocityConsumer != null) {
            double linearVelocityMps = angularVelocityRadPerSec * ShooterConstants.SHOOTER_WHEEL_RADIUS.in(Meters);
            wheelVelocityConsumer.accept(MetersPerSecond.of(linearVelocityMps));
        }

        // shooter hood simulation
        hoodMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double hoodMotorVoltage = hoodMotorSimState.getMotorVoltageMeasure().in(Volts);
        hoodSim.setInputVoltage(hoodMotorVoltage);
        hoodSim.update(SIM_PERIOD_SECONDS);

        double hoodAngleRad = hoodSim.getAngleRads();
        double hoodAngularVelocityRadPerSec = hoodSim.getVelocityRadPerSec();

        hoodMotorSimState.setRawRotorPosition(Radians.of(hoodAngleRad * ShooterConstants.HOOD_GEAR_RATIO));
        hoodMotorSimState.setRotorVelocity(RadiansPerSecond.of(hoodAngularVelocityRadPerSec * ShooterConstants.HOOD_GEAR_RATIO));


        if (hoodPositionConsumer != null) {
            hoodPositionConsumer.accept(Radians.of(hoodAngleRad));
        }   

    }
}
