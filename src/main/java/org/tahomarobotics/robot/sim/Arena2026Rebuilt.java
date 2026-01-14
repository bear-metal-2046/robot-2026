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

import org.dyn4j.dynamics.Body;
import org.dyn4j.world.World;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

/**
 * Extended the default Arena to include some needed functionality
 */
public class Arena2026Rebuilt extends SimulatedArena {

    public static final class FieldObstacleMap extends FieldMap {

        private static final double FIELD_X_MIN =  0.00000;
        private static final double FIELD_X_MAX = 16.54105;
        private static final double FIELD_Y_MIN =  0.00000;
        private static final double FIELD_Y_MAX =  8.06926;

        private static final double HUB_X_LEN = 1.19380;
        private static final double HUB_Y_LEN = 1.19380;
        private static final double HUB_X = 4.625594;
        private static final double HUB_Y = 4.03463;

        private static final double UPRIGHT_X_LEN = Units.inchesToMeters(3.5);
        private static final double UPRIGHT_Y_LEN = Units.inchesToMeters(1.5);
        private static final double UPRIGHT_OFFSET_FROM_END_WALL = 1.06204;
        private static final double UPRIGHT_OFFSET_FROM_SIDE_WALL = 3.31524;
        private static final double UPRIGHT_Y_SPACING = Units.inchesToMeters(33.75);
        
        private static final double TRENCH_WALL_Y_LEN = Units.inchesToMeters(12.0);
        private static final double TRENCH_WALL_X_LEN = Units.inchesToMeters(47.0);
        private static final double TRENCH_WALL_OFFSET_FROM_END_WALL = 4.61769;
        private static final double TRENCH_WALL_OFFSET_FROM_SIDE_WALL = 1.43113;
        

        public FieldObstacleMap() {
            
            // blue wall
            addBorderLine(
                new Translation2d(FIELD_X_MIN, FIELD_Y_MIN), 
                new Translation2d(FIELD_X_MIN, FIELD_Y_MAX));

            // red wall
            addBorderLine(
                new Translation2d(FIELD_X_MAX, FIELD_Y_MIN), 
                new Translation2d(FIELD_X_MAX, FIELD_Y_MAX));

            // scoring area walls
            addBorderLine(
                new Translation2d(FIELD_X_MIN, FIELD_Y_MIN), 
                new Translation2d(FIELD_X_MAX, FIELD_Y_MIN));

            // opposite side
            addBorderLine(
                new Translation2d(FIELD_X_MIN,  FIELD_Y_MAX), 
                new Translation2d(FIELD_X_MAX , FIELD_Y_MAX));

            // blue tower uprights
            addRectangularObstacle(UPRIGHT_X_LEN, UPRIGHT_Y_LEN,
                new Pose2d(UPRIGHT_OFFSET_FROM_END_WALL, UPRIGHT_OFFSET_FROM_SIDE_WALL, new Rotation2d()));
            addRectangularObstacle(UPRIGHT_X_LEN, UPRIGHT_Y_LEN,
                new Pose2d(UPRIGHT_OFFSET_FROM_END_WALL, UPRIGHT_OFFSET_FROM_SIDE_WALL + UPRIGHT_Y_SPACING, new Rotation2d()));

            // red tower uprights
            addRectangularObstacle(UPRIGHT_X_LEN, UPRIGHT_Y_LEN,
                new Pose2d(FIELD_X_MAX - UPRIGHT_OFFSET_FROM_END_WALL, FIELD_Y_MAX - UPRIGHT_OFFSET_FROM_SIDE_WALL, new Rotation2d()));
            addRectangularObstacle(UPRIGHT_X_LEN, UPRIGHT_Y_LEN,
                new Pose2d(FIELD_X_MAX - UPRIGHT_OFFSET_FROM_END_WALL, FIELD_Y_MAX - UPRIGHT_OFFSET_FROM_SIDE_WALL - UPRIGHT_Y_SPACING, new Rotation2d()));

            // blue hub
            addRectangularObstacle(HUB_X_LEN, HUB_Y_LEN, 
                new Pose2d(HUB_X, HUB_Y, new Rotation2d()));

            // red hub
            addRectangularObstacle(HUB_X_LEN, HUB_Y_LEN, 
                new Pose2d(FIELD_X_MAX - HUB_X, HUB_Y, new Rotation2d()));


            // blue depot (short)

            // red depot (short)

            // blue bump ramp

            // red bump ramp

            // blue trench wall
            addRectangularObstacle(TRENCH_WALL_X_LEN, TRENCH_WALL_Y_LEN,
                new Pose2d(TRENCH_WALL_OFFSET_FROM_END_WALL, TRENCH_WALL_OFFSET_FROM_SIDE_WALL, new Rotation2d()));
            addRectangularObstacle(TRENCH_WALL_X_LEN, TRENCH_WALL_Y_LEN,
                new Pose2d(TRENCH_WALL_OFFSET_FROM_END_WALL, FIELD_Y_MAX - TRENCH_WALL_OFFSET_FROM_SIDE_WALL, new Rotation2d()));

            // red trench wall
            addRectangularObstacle(TRENCH_WALL_X_LEN, TRENCH_WALL_Y_LEN,
                new Pose2d(FIELD_X_MAX - TRENCH_WALL_OFFSET_FROM_END_WALL, TRENCH_WALL_OFFSET_FROM_SIDE_WALL, new Rotation2d()));
            addRectangularObstacle(TRENCH_WALL_X_LEN, TRENCH_WALL_Y_LEN,
                new Pose2d(FIELD_X_MAX - TRENCH_WALL_OFFSET_FROM_END_WALL, FIELD_Y_MAX - TRENCH_WALL_OFFSET_FROM_SIDE_WALL, new Rotation2d()));

        }
    }

    static {
        SimulatedArena.overrideInstance(new Arena2026Rebuilt());
    }
    private AbstractDriveTrainSimulation driveTrainSimulation = null;
    
    public static Arena2026Rebuilt getInstance() {
        var arena = SimulatedArena.getInstance();
        assert(arena instanceof Arena2026Rebuilt);
        return (Arena2026Rebuilt) arena;
    }

    private Arena2026Rebuilt() {
        super(new FieldObstacleMap());
    }

    public void setDriveTrainSimulation(AbstractDriveTrainSimulation driveTrainSimulation) {
        super.addDriveTrainSimulation(driveTrainSimulation);
        this.driveTrainSimulation = driveTrainSimulation;
    }

    public Pose2d getRobotPose() {
        if (driveTrainSimulation != null) {
            return driveTrainSimulation.getSimulatedDriveTrainPose();
        } else {
            return new Pose2d();
        }
    }

    @Override
    public void placeGamePiecesOnField() {
        // TODO: need to add balls

        // addGamePiece(...)
    }

    public World<Body> getWorld() {
        return this.physicsWorld;
    }



}
