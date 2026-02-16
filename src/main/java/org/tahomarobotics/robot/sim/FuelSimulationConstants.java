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

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import org.dyn4j.collision.Filter;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.tahomarobotics.robot.chassis.ChassisConstants;
import org.tahomarobotics.robot.sim.FuelRollerBodies.RollerConfig;
import org.tahomarobotics.robot.sim.FuelWallBodies.WallConfig;

import com.jme3.math.Vector3f;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;

public class FuelSimulationConstants {

    static final String FUEL_TYPE = RebuiltFuelOnField.REBUILT_FUEL_INFO.type();

    // Fuel game piece properties
    static final float FUEL_RADIUS = 0.150f / 2f; // meters
    static final float FUEL_MASS = 0.215f;  // kg 
    static final Angle DEPLOYED_COLLECTOR_ANGLE = Degrees.of(10d);
    static final AngularVelocity MIN_INTAKE_VELOCITY = DegreesPerSecond.of(0.1);
    static final Distance BUMPER_THICKNESS = Inches.of(5);
    static final Distance COLLECTOR_WIDTH = ChassisConstants.BUMPER_SIZE.minus(BUMPER_THICKNESS.times(2));
    static final Distance COLLECTOR_EXTENSION = Inches.of(3.0);
    static final int NUMBER_OF_FUEL_COLLECTOR_SEGMENTS = (int) (COLLECTOR_WIDTH.in(Meters) / (FUEL_RADIUS * 2) + 0.5);
    static final Distance FUEL_COLLECTOR_SEGMENT_WIDTH = COLLECTOR_WIDTH.div(NUMBER_OF_FUEL_COLLECTOR_SEGMENTS);
    public static final Filter COLLECTOR_INTAKE_FILTER = new Filter() {
        @Override
        public boolean isAllowed(Filter filter) {
            return true;
        }
    };
    

    // Cylinder axis constants for CylinderCollisionShape
    static final int AXIS_X = 0;
    static final int AXIS_Y = 1;
    static final int AXIS_Z = 2;

     
    // Collision groups
    static final int GROUP_SPHERE = 1 << 2; // 0x4  (fuel)
    static final int GROUP_STRUCTURE = 1 << 3; // 0x8  (walls, rollers)
    
    static Vector3f inchesToMeters(double x, double y, double z) {
        return new Vector3f((float)Units.inchesToMeters(x), (float)Units.inchesToMeters(y), (float)Units.inchesToMeters(z));
    }


    static final float COLLECTOR_RADIUS = (float)(Inches.of(1.0).in(Meters));
    static final float FUEL_HEIGHT_AT_INTAKE = FUEL_RADIUS + COLLECTOR_RADIUS * 2f;
    static final float COLLECTOR_SMALLER_RADIUS = (float)(Inches.of(0.625).in(Meters));
    static final float HOPPER_RADIUS = (float)(Inches.of(0.625).in(Meters));
    static final float INDEXER_RADIUS = (float)(Inches.of(1.0).in(Meters));
    static final float INDEXER_SMALLER_RADIUS = (float)(Inches.of(0.825).in(Meters));
    static final float INDEXER_FLAPPER_RADIUS = (float)(Inches.of(2.5).in(Meters));
    static final float CORNER_RADIUS = (float)(Inches.of(1.125).in(Meters));
    static final float SHOOTER_RADIUS = (float)(Inches.of(2.0).in(Meters));
    
    // half lengths for all but shooter and indexer is modeled as one continuous roller
    static final float COLLECTOR_LENGTH = (float)(Inches.of(22.74474/2d).in(Meters));
    static final float HOPPER_SHORT_LENGTH = (float)(Inches.of(15.72571/2d).in(Meters));
    static final float HOPPER_LONG_LENGTH = (float)(Inches.of(26.72571/2d).in(Meters));
    static final float FLAPPER_LENGTH = (float)(Inches.of(14.88000/2d).in(Meters));
    static final float INDEXER_LENGTH = (float)(Inches.of(11.78758/2d).in(Meters));
    static final float CORNER_LENGTH = (float)(Inches.of(2.980/2d).in(Meters));
    static final float SHOOTER_LENGTH = (float)(Inches.of(11.81250/2d).in(Meters));

    static final Vector3f SHOOTER_PIVOT = inchesToMeters(0.0, 18.364, -10.465);
    
    static final double WALL_HALF_THICKNESS = 0.125/2d;
    static final double WALL_HALF_HEIGHT = 16.0/2d;
    static final double SIDE_WALL_HALF_LENGTH = 27d/2d;
    static final double FRONT_WALL_HALF_LENGTH = 27d/2d;
    static final double TOP_OF_WALLS = 21.375;

    static final double INDEXER_OUTER_WALL_POSITION_X = 8.000;
    static final double INDEXER_INNER_WALL_POSITION_X = 1.875;
    static final double INDEXER_OUTER_WALL_HALF_LENGTH = 8d/2d;
    static final double INDEXER_OUTER_WALL_POSITION_Z = -3.120 - INDEXER_OUTER_WALL_HALF_LENGTH;
    static final double INDEXER_INNER_WALL_HALF_LENGTH = 5.685/2d;
    static final double INDEXER_INNER_WALL_POSITION_Z = -5.435 - INDEXER_INNER_WALL_HALF_LENGTH;
    
    static final double INDEXER_CENTER_WALL_HALF_LENGTH = 3.570/2d;
    static final double INDEXER_CENTER_WALL_POSITION_Z = INDEXER_CENTER_WALL_HALF_LENGTH - 2.435;
    static final double INDEXER_CENTER_WALL_HALF_HEIGHT = 4d/2d;
    static final double INDEXER_CENTER_WALL_POSITION_Y = 10.186 - INDEXER_CENTER_WALL_HALF_HEIGHT;

    static final double INDEXER_WEDGE_HALF_LENGTH = 3.0/2d;
    static final float INDEXER_WEDGE_ROTATION_Y = (float)Degrees.of(31.14).in(Radians);
    static final double INDEXER_WEDGE_POSITION_X = INDEXER_INNER_WALL_POSITION_X/2d;
    static final double INDEXER_WEDGE_POSITION_Z = -(2.435 + 5.435)/2d;

    static final double MOVEABLE_SIDE_WALL_HALF_LENGTH = 19.561/2d;
    static final double MOVEABLE_FRONT_WALL_HALF_LENGTH = 25.963/2d;
    static final double MOVEABLE_FRONT_WALL_POSITION_Z = 13.358;
    static final double MOVEABLE_WALL_HALF_HEIGHT = 12.688/2d;

    static final float SHOOTER_HOOD_RADIUS = (float)Units.inchesToMeters(7.285);
    static final float SHOOTER_HOOD_PANEL_HALF_THICKNESS = (float)Units.inchesToMeters(WALL_HALF_THICKNESS);
    static final int SHOOTER_HOOD_SEGMENTS = 9;
    static final float SHOOTER_HOOD_ARC_SWEEP = (float)Degrees.of(30).in(Radians);


    static final Vector3f COLLECTOR_PIVOT = inchesToMeters(0.0, 7.25, 11.937);
    static final Vector3f COLLECTOR_PIN = inchesToMeters(0.0, 11.164, 6.501);
    static final Vector3f EXPANSION_PIN = inchesToMeters(0.0, 9.405, 1.437);
    static final Angle COLLECTOR_MAX_ANGLE = Degrees.of(138.0);
    static final Vector3f COLLECTOR_PIN_OFFSET = COLLECTOR_PIN.subtract(COLLECTOR_PIVOT, new Vector3f());
    static final float LINKAGE_LENGTH_METERS = COLLECTOR_PIN.distance(EXPANSION_PIN);
    static final float LINKAGE_LENGTH_METERS_SQ = LINKAGE_LENGTH_METERS * LINKAGE_LENGTH_METERS;

    static final RollerConfig TOP_COLLECTOR_ROLLER = new RollerConfig(COLLECTOR_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 15.815, 4.175), AXIS_X);
    static final RollerConfig BOTTOM_COLLECTOR_ROLLER = new RollerConfig(COLLECTOR_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 15.930, 11.643), AXIS_X);
    static final RollerConfig BOTTOM_SMALL_COLLECTOR_ROLLER = new RollerConfig(COLLECTOR_SMALLER_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 15.930, 11.643), AXIS_X);

    static final RollerConfig HOPPER_REAR_0_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 4.616, -3.204), AXIS_X);
    static final RollerConfig HOPPER_REAR_1_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 4.768, -1.756), AXIS_X);
    
    static final RollerConfig HOPPER_MID_0_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 4.972, 0.202), AXIS_X);
    static final RollerConfig HOPPER_MID_1_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 5.175, 2.122), AXIS_X);
    static final RollerConfig HOPPER_MID_2_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 5.379, 4.077), AXIS_X);
    
    static final RollerConfig HOPPER_FRONT_0_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.583, 5.996), AXIS_X);
    static final RollerConfig HOPPER_FRONT_1_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.735, 7.454), AXIS_X);
    static final RollerConfig HOPPER_FRONT_2_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.887, 8.902), AXIS_X);
    static final RollerConfig HOPPER_FRONT_3_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 6.039, 10.350), AXIS_X);
    static final RollerConfig HOPPER_FRONT_4_ROLLER = new RollerConfig(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 6.191, 11.798), AXIS_X);

    static final RollerConfig INDEXER_REAR_0_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 4.938, -7.368), AXIS_X);
    static final RollerConfig INDEXER_REAR_1_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 6.565, -9.831), AXIS_X);
    static final RollerConfig INDEXER_REAR_2_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 9.020, -11.470), AXIS_X);
    static final RollerConfig INDEXER_REAR_3_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 11.919, -12.028), AXIS_X);
    static final RollerConfig INDEXER_REAR_4_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 14.973, -11.258), AXIS_X);

    static final RollerConfig INDEXER_FRONT_0_ROLLER = new RollerConfig(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 11.852, -4.570), AXIS_X);
    static final RollerConfig INDEXER_FRONT_1_ROLLER = new RollerConfig(INDEXER_SMALLER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 13.653, -3.783), AXIS_X);
    static final RollerConfig INDEXER_FLAPPER_ROLLER = new RollerConfig(INDEXER_FLAPPER_RADIUS, FLAPPER_LENGTH, inchesToMeters(0, 13.869, 0.157), AXIS_X);

    static final RollerConfig INDEXER_LEFT_CORNER_0_ROLLER = new RollerConfig(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(-12.275, 7.3625, -1.2625), AXIS_Y);
    static final RollerConfig INDEXER_LEFT_CORNER_1_ROLLER = new RollerConfig(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(-10.3125, 7.3625, -2.747), AXIS_Y);
    static final RollerConfig INDEXER_RIGHT_CORNER_0_ROLLER = new RollerConfig(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(10.3125, 7.3625, -2.747), AXIS_Y);
    static final RollerConfig INDEXER_RIGHT_CORNER_1_ROLLER = new RollerConfig(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(12.275, 7.3625, -1.2625), AXIS_Y);

    static final RollerConfig SHOOTER_WHEEL = new RollerConfig(SHOOTER_RADIUS, SHOOTER_LENGTH, SHOOTER_PIVOT, AXIS_X);

    static final WallConfig LEFT_STATIONARY_HOPPER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
                inchesToMeters(-FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0d));

    static final WallConfig RIGHT_STATIONARY_HOPPER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
                inchesToMeters(FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0d));

    static final WallConfig LEFT_OUTER_INDEXER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_HALF_LENGTH),
                inchesToMeters(INDEXER_OUTER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_POSITION_Z));

    static final WallConfig LEFT_INNER_INDEXER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_INNER_WALL_HALF_LENGTH),
                inchesToMeters(INDEXER_INNER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_INNER_WALL_POSITION_Z));
    
    static final WallConfig RIGHT_INNER_INDEXER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_INNER_WALL_HALF_LENGTH),
                inchesToMeters(-INDEXER_INNER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_INNER_WALL_POSITION_Z));
    
    static final WallConfig RIGHT_OUTER_INDEXER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_HALF_LENGTH),
                inchesToMeters(-INDEXER_OUTER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_POSITION_Z));

    static final WallConfig CENTER_INDEXER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_CENTER_WALL_HALF_LENGTH),
                inchesToMeters(0d, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_CENTER_WALL_POSITION_Z));

    static final WallConfig LEFT_CENTER_DIVIDER_WEDGE = new WallConfig( 
                inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_WEDGE_HALF_LENGTH),
                inchesToMeters(INDEXER_WEDGE_POSITION_X, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_WEDGE_POSITION_Z),
                new Vector3f(0, -INDEXER_WEDGE_ROTATION_Y, 0));

    static final WallConfig RIGHT_CENTER_DIVIDER_WEDGE = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_WEDGE_HALF_LENGTH),
                inchesToMeters(-INDEXER_WEDGE_POSITION_X, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_WEDGE_POSITION_Z),
                new Vector3f(0, INDEXER_WEDGE_ROTATION_Y, 0));

    static final WallConfig FRONT_EXPANDING_HOPPER_WALL = new WallConfig(
                inchesToMeters(MOVEABLE_FRONT_WALL_HALF_LENGTH, MOVEABLE_WALL_HALF_HEIGHT, WALL_HALF_THICKNESS),
                inchesToMeters(0, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_FRONT_WALL_POSITION_Z));

    static final WallConfig LEFT_EXPANDING_HOPPER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH),
                inchesToMeters(-MOVEABLE_FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT,
                        MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH));

    static final WallConfig RIGHT_EXPANDING_HOPPER_WALL = new WallConfig(
                inchesToMeters(WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH),
                inchesToMeters(MOVEABLE_FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT,
                        MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH));
                        
    static final Vector3f LEFT_OUTER_FRONT_FUEL = inchesToMeters(-8.85, 9.0, 3.8);
    static final Vector3f LEFT_INNER_FRONT_FUEL = inchesToMeters(-2.95, 9.0, 3.8);
    static final Vector3f RIGHT_INNER_FRONT_FUEL = inchesToMeters(2.95, 9.0, 3.8);
    static final Vector3f RIGHT_OUTER_FRONT_FUEL = inchesToMeters(8.85, 9.0, 3.8);
    static final Vector3f LEFT_MIDDLE_FUEL = inchesToMeters(-5.9, 8.637, -1.317);
    static final Vector3f RIGHT_MIDDLE_FUEL = inchesToMeters(5.9, 8.637, -1.317);
    static final Vector3f LEFT_BACK_FUEL = inchesToMeters(-5.9, 9.207, -7.226);
    static final Vector3f RIGHT_BACK_FUEL = inchesToMeters(5.9, 9.207, -7.226);

    static final Vector3f INITIAL_BOUNDING_BOX_CENTER = inchesToMeters(0, 21.375f/2f, 0);
    static final Vector3f INITIAL_BOUNDING_BOX_EXTENTS = inchesToMeters(27f/2f, 21.375f, 27f/2f);
}