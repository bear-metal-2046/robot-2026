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
package org.tahomarobotics.robot.sim;

import org.ironmaple.simulation.IntakeSimulation.IntakeSide;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.tahomarobotics.robot.chassis.ChassisConstants;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.dyn4j.collision.Filter;
import org.dyn4j.geometry.Rectangle;
import org.dyn4j.geometry.Vector2;
import org.ironmaple.simulation.IntakeSimulation;

public class CollectorIntakeSimulation extends AbstractSimulation {

    public static final Filter COLLECTOR_INTAKE_FILTER = new Filter() {
        @Override
        public boolean isAllowed(Filter filter) {
            return true;
        }
    };

    private static final String FUEL = RebuiltFuelOnField.REBUILT_FUEL_INFO.type();
    private static final Distance FUEL_SIZE = RebuiltFuelOnField.REBUILT_FUEL_INFO.gamePieceHeight();
    private static final Distance BUMPER_THICKNESS = Inches.of(5);
    private static final Distance COLLECTOR_WIDTH = ChassisConstants.BUMPER_SIZE.minus(BUMPER_THICKNESS.times(2));
    private static final Distance COLLECTOR_EXTENSION = Inches.of(3.0);
    private static final LinearVelocity MIN_COLLECTOR_VELOCITY = MetersPerSecond.of(0.1);
    private static final int NUMBER_OF_FUEL_COLLECTOR_SEGMENTS = (int) (COLLECTOR_WIDTH.in(Meters)
            / FUEL_SIZE.in(Meters) + 0.5);
    private static final Distance FUEL_COLLECTOR_SEGMENT_WIDTH = COLLECTOR_WIDTH.div(NUMBER_OF_FUEL_COLLECTOR_SEGMENTS);

    private final IntakeSimulation collectorFullWidth;
    private final IntakeSimulation[] intakeSimulations = new IntakeSimulation[NUMBER_OF_FUEL_COLLECTOR_SEGMENTS];

    private final BooleanSupplier isCollectorDeployed;
    private final Supplier<LinearVelocity> collectorVelocity;
    private final HopperGamePieceSimulation hopperSimulation;

    public CollectorIntakeSimulation(HopperGamePieceSimulation hopperSimulation) {
        this(hopperSimulation, () -> true, () -> MetersPerSecond.of(1.0));
    }

    public CollectorIntakeSimulation(HopperGamePieceSimulation hopperSimulation, BooleanSupplier isCollectorDeployed,
            Supplier<LinearVelocity> collectorVelocity) {
        super(CollectorIntakeSimulation.class.getSimpleName());

        this.hopperSimulation = hopperSimulation;

        this.isCollectorDeployed = isCollectorDeployed;
        this.collectorVelocity = collectorVelocity;

        Arena2026Rebuilt arena = Arena2026Rebuilt.getInstance();
        AbstractDriveTrainSimulation driveTrainSimulation = arena.getDriveTrainSimulation();

        // full-width collector intake that only pushes fuel, no collection
        collectorFullWidth = IntakeSimulation.OverTheBumperIntake(
                FUEL, driveTrainSimulation, COLLECTOR_WIDTH, COLLECTOR_EXTENSION,
                IntakeSide.FRONT, 0);
        collectorFullWidth.setFilter(COLLECTOR_INTAKE_FILTER);

        // segmented collector intakes that collect fuel
        for (int i = 0; i < NUMBER_OF_FUEL_COLLECTOR_SEGMENTS; i++) {
            final Rectangle intakeRectangle = new Rectangle(FUEL_COLLECTOR_SEGMENT_WIDTH.in(Meters),
                    COLLECTOR_EXTENSION.in(Meters));
            intakeRectangle.rotate(Math.toRadians(90));
            // translate forward (+x) half the width of bumper plus half the collector
            // extension
            double x = driveTrainSimulation.config.bumperLengthX.in(Meters) / 2 + COLLECTOR_EXTENSION.in(Meters) / 2
                    - 0.01;
            // translate sideways (+y) to position each segment starting half the collector
            // width
            double y = -COLLECTOR_WIDTH.in(Meters) / 2 + FUEL_COLLECTOR_SEGMENT_WIDTH.in(Meters) / 2
                    + i * FUEL_COLLECTOR_SEGMENT_WIDTH.in(Meters);
            intakeRectangle.translate(new Vector2(x, y));
            intakeSimulations[i] = new IntakeSimulation(
                    FUEL,
                    driveTrainSimulation,
                    intakeRectangle,
                    1);
            intakeSimulations[i].setFilter(COLLECTOR_INTAKE_FILTER);
        }
    }

    private void collectFuel() {
        collectorFullWidth.stopIntake(); // stops pushing fuel
        for (IntakeSimulation intakeSimulation : intakeSimulations) {
            intakeSimulation.startIntake(); // starts collecting fuel
        }
    }

    private void deployCollectorOnly() {
        collectorFullWidth.startIntake(); // pushes fuel
        for (IntakeSimulation intakeSimulation : intakeSimulations) {
            intakeSimulation.stopIntake(); // doesn't collect fuel
        }
    }

    private void retractCollector() {
        collectorFullWidth.stopIntake(); // stops pushing fuel
        for (IntakeSimulation intakeSimulation : intakeSimulations) {
            intakeSimulation.stopIntake(); // stops collecting fuel
        }

    }

    @Override
    public void simulationPeriodic(int subFrame) {

        if (subFrame != 0) {
            return;
        }

        // mode the intakes
        if (isCollectorDeployed.getAsBoolean()) {
            // check collector velocity
            if (collectorVelocity.get().gt(MIN_COLLECTOR_VELOCITY)) {
                collectFuel();
            } else {
                deployCollectorOnly();
            }
        } else {
            retractCollector();
        }

        for (IntakeSimulation intakeSimulation : intakeSimulations) {
            if (intakeSimulation.obtainGamePieceFromIntake()) {
                Vector2 gamePiecePosition = intakeSimulation.getShape().getCenter();

                hopperSimulation.addFuelFromCollector((float) gamePiecePosition.y);
            }
        }
    }

}
