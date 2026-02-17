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

import com.jme3.bounding.BoundingBox;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.jme3.system.NativeLibraryLoader;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RevolutionsPerSecond;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import java.util.stream.Collectors;

import org.dyn4j.geometry.Rectangle;
import org.dyn4j.geometry.Vector2;
import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.IntakeSimulation.IntakeSide;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.ironmaple.simulation.gamepieces.GamePiece;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.junction.Logger;

import static org.tahomarobotics.robot.sim.FuelSimulationConstants.*;

/**
 * Simulation of the robot fuel interactions. This uses a different physics
 * engine
 * than the rest of the robot simulation. Coordinates +Z is forward, +Y is up
 * and +X is right.
 */
public class FuelSimulation extends AbstractSimulation {

    // Load native Bullet physics library before any physics objects are created
    static {
        NativeLibraryLoader.loadNativeLibrary("bulletjme", true);
    }

    private final Arena2026Rebuilt arena;
    private final PhysicsSpace physicsSpace;
    private final FuelRollerBodies collectorRollers;
    private final FuelRollerBodies hopperRollers;
    private final FuelRollerBodies indexerRollers;
    private final FuelRollerBodies shooterRollers;
    private final FuelWallBodies shooterFixedHood;
    private final FuelWallBodies shooterMoveableHood;
    private float shooterHoodAngleRadians = 0f;
    private FuelWallBodies hopperWalls;
    private FuelWallBodies indexerWalls;
    private FuelWallBodies expandingWalls;

    private final Supplier<Angle> collectorPivotPositionSupplier;
    private final Supplier<AngularVelocity> collectorRollerVelocitySupplier;
    private final Supplier<AngularVelocity> hopperRollerVelocitySupplier;
    private final Supplier<AngularVelocity> indexerRollerVelocitySupplier;
    private final Supplier<AngularVelocity> shooterRollerVelocitySupplier;
    private final Supplier<Angle> shooterHoodAngleSupplier;
    private final List<PhysicsRigidBody> fuelBodies = new ArrayList<>();

    private final IntakeSimulation collectorFullWidth;
    private final IntakeSimulation[] intakeSimulations = new IntakeSimulation[NUMBER_OF_FUEL_COLLECTOR_SEGMENTS];

    private final BoundingBox fuelBoundingBox;

    private static final float EXPANSION_ZERO = calculateExpansionPosition(0f);
 
    public FuelSimulation(
            Arena2026Rebuilt arena,
            Supplier<Angle> collectorPivotPositionSupplier,
            Supplier<AngularVelocity> collectorRollerVelocitySupplier,
            Supplier<AngularVelocity> hopperRollerVelocitySupplier,
            Supplier<AngularVelocity> indexerRollerVelocitySupplier,
            Supplier<AngularVelocity> shooterRollerVelocitySupplier,
            Supplier<Angle> shooterHoodAngleSupplier) {

        super(FuelSimulation.class.getSimpleName());
        this.arena = arena;
        this.collectorPivotPositionSupplier = collectorPivotPositionSupplier;
        this.collectorRollerVelocitySupplier = collectorRollerVelocitySupplier;
        this.hopperRollerVelocitySupplier = hopperRollerVelocitySupplier;
        this.indexerRollerVelocitySupplier = indexerRollerVelocitySupplier;
        this.shooterRollerVelocitySupplier = shooterRollerVelocitySupplier;
        this.shooterHoodAngleSupplier = shooterHoodAngleSupplier;

        physicsSpace = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        // Substepping and solver iterations can be increased for better accuracy at the cost of CPU time.
        // The default settings work well for our purposes, but can be tweaked if needed.
        physicsSpace.setAccuracy(1f/120f); // x2 default accuracy for better stability
        physicsSpace.setGravity(new Vector3f(0, -9.81f, 0));

        // ---- collector ----
        collectorRollers = new FuelRollerBodies(physicsSpace);
        collectorRollers.addRoller(TOP_COLLECTOR_ROLLER);
        collectorRollers.addRoller(BOTTOM_COLLECTOR_ROLLER, -1f);
        collectorRollers.addRoller(BOTTOM_SMALL_COLLECTOR_ROLLER, -1f);

        // ---- hopper ----
        hopperRollers = new FuelRollerBodies(physicsSpace);
        hopperRollers.addRoller(HOPPER_REAR_0_ROLLER);
        hopperRollers.addRoller(HOPPER_REAR_1_ROLLER);
        hopperRollers.addRoller(HOPPER_MID_0_ROLLER);
        hopperRollers.addRoller(HOPPER_MID_1_ROLLER);
        hopperRollers.addRoller(HOPPER_MID_2_ROLLER);
        hopperRollers.addRoller(HOPPER_FRONT_0_ROLLER);
        hopperRollers.addRoller(HOPPER_FRONT_1_ROLLER);
        hopperRollers.addRoller(HOPPER_FRONT_2_ROLLER);
        hopperRollers.addRoller(HOPPER_FRONT_3_ROLLER);
        hopperRollers.addRoller(HOPPER_FRONT_4_ROLLER);

        // ---- indexer ----
        indexerRollers = new FuelRollerBodies(physicsSpace);
        indexerRollers.addRoller(INDEXER_REAR_0_ROLLER);
        indexerRollers.addRoller(INDEXER_REAR_1_ROLLER);
        indexerRollers.addRoller(INDEXER_REAR_2_ROLLER);
        indexerRollers.addRoller(INDEXER_REAR_3_ROLLER);
        indexerRollers.addRoller(INDEXER_REAR_4_ROLLER);

        indexerRollers.addRoller(INDEXER_FRONT_0_ROLLER, -1f);
        indexerRollers.addRoller(INDEXER_FRONT_1_ROLLER, -1f);
        indexerRollers.addRoller(INDEXER_FLAPPER_ROLLER, -1f);

        indexerRollers.addRoller(INDEXER_LEFT_CORNER_0_ROLLER);
        indexerRollers.addRoller(INDEXER_LEFT_CORNER_1_ROLLER);
        indexerRollers.addRoller(INDEXER_RIGHT_CORNER_0_ROLLER, -1f);
        indexerRollers.addRoller(INDEXER_RIGHT_CORNER_1_ROLLER, -1f);

        // ---- shooter ----
        shooterRollers = new FuelRollerBodies(physicsSpace);
        shooterRollers.addRoller(SHOOTER_WHEEL);

        // ---- Stationary hopper walls ----
        hopperWalls = new FuelWallBodies(physicsSpace);
        hopperWalls.addWall(LEFT_STATIONARY_HOPPER_WALL);
        hopperWalls.addWall(RIGHT_STATIONARY_HOPPER_WALL);

        // ---- indexer walls ----
        indexerWalls = new FuelWallBodies(physicsSpace);
        indexerWalls.addWall(LEFT_OUTER_INDEXER_WALL);
        indexerWalls.addWall(LEFT_INNER_INDEXER_WALL);
        indexerWalls.addWall(RIGHT_INNER_INDEXER_WALL);
        indexerWalls.addWall(RIGHT_OUTER_INDEXER_WALL);
        indexerWalls.addWall(CENTER_INDEXER_WALL);
        indexerWalls.addWall(LEFT_CENTER_DIVIDER_WEDGE);
        indexerWalls.addWall(RIGHT_CENTER_DIVIDER_WEDGE);

        // ---- Moveable expanding walls ----
        expandingWalls = new FuelWallBodies(physicsSpace);
        expandingWalls.addWall(FRONT_EXPANDING_HOPPER_WALL);
        expandingWalls.addWall(LEFT_EXPANDING_HOPPER_WALL);
        expandingWalls.addWall(RIGHT_EXPANDING_HOPPER_WALL);

        // ---- Fixed Shooter hood (curved wall) ----
        shooterFixedHood = new FuelWallBodies(physicsSpace);
        shooterFixedHood.addCurvedWall(
                SHOOTER_PIVOT,
                Vector3f.UNIT_X,
                SHOOTER_HOOD_RADIUS,
                SHOOTER_LENGTH,
                SHOOTER_HOOD_PANEL_HALF_THICKNESS,
                SHOOTER_HOOD_SEGMENTS,
                SHOOTER_HOOD_ARC_SWEEP);
        shooterFixedHood.setRotation(0f, SHOOTER_PIVOT, Vector3f.UNIT_X);

        // ---- Movable Shooter hood (curved wall) ----
        shooterMoveableHood = new FuelWallBodies(physicsSpace);
        shooterMoveableHood.addCurvedWall(
                SHOOTER_PIVOT,
                Vector3f.UNIT_X,
                SHOOTER_HOOD_RADIUS,
                SHOOTER_LENGTH,
                SHOOTER_HOOD_PANEL_HALF_THICKNESS,
                SHOOTER_HOOD_SEGMENTS,
                SHOOTER_HOOD_ARC_SWEEP);
        shooterMoveableHood.setRotation(shooterHoodAngleRadians, SHOOTER_PIVOT, Vector3f.UNIT_X);

        AbstractDriveTrainSimulation driveTrainSimulation = arena.getDriveTrainSimulation();
        
        // full-width collector intake that only pushes fuel, no collection
        collectorFullWidth = IntakeSimulation.OverTheBumperIntake(
                FUEL_TYPE, driveTrainSimulation, COLLECTOR_WIDTH, COLLECTOR_EXTENSION,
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
                    FUEL_TYPE,
                    driveTrainSimulation,
                    intakeRectangle,
                    1);
            intakeSimulations[i].setFilter(COLLECTOR_INTAKE_FILTER);
        }


        fuelBoundingBox =new BoundingBox();
    }

     /**
     * Adds a fuel game piece to the hopper at the specified location.
     *
     * @param location the starting location for the fuel in hopper coordinates
     * @return the PhysicsRigidBody representing the fuel
     */
    private void addFuel(Vector3f location) {

        SphereCollisionShape shape = new SphereCollisionShape(FUEL_RADIUS);
        PhysicsRigidBody body = new PhysicsRigidBody(shape, FUEL_MASS);
        body.setPhysicsLocation(location);
        body.setCollisionGroup(GROUP_SPHERE);
        body.setCollideWithGroups(GROUP_STRUCTURE | GROUP_SPHERE);
        // Bias fuel to roll and settle instead of sticking
        body.setFriction(0.08f);
        body.setRollingFriction(0.005f);
        body.setRestitution(0.03f);
        body.setDamping(0.05f, 0.1f);
        body.setSleepingThresholds(0.04f, 0.04f);

        // Lower the contact processing threshold to improve stability when fuel is resting on surfaces
        body.setContactProcessingThreshold(0.01f);

        // CCD (Continuous Collision Detection) to prevent tunneling through walls at high speed
        body.setCcdMotionThreshold(FUEL_RADIUS);
        body.setCcdSweptSphereRadius(FUEL_RADIUS * 0.5f);

        physicsSpace.addCollisionObject(body);
        fuelBodies.add(body);
    }


    static float calculateExpansionPosition(float collectorAngle) {
        // collectorAngle is measured from the fully retracted orientation (zero aligns
        // with +Z, positive rotates toward +Y)
        float cosAngle = (float) Math.cos(collectorAngle);
        float sinAngle = (float) Math.sin(collectorAngle);

        float rotatedY = COLLECTOR_PIN_OFFSET.y * cosAngle - COLLECTOR_PIN_OFFSET.z * sinAngle;
        float rotatedZ = COLLECTOR_PIN_OFFSET.y * sinAngle + COLLECTOR_PIN_OFFSET.z * cosAngle;

        float collectorPinY = COLLECTOR_PIVOT.y + rotatedY;
        float collectorPinZ = COLLECTOR_PIVOT.z + rotatedZ;

        float deltaY = collectorPinY - EXPANSION_PIN.y;
        float deltaZ = (float) Math.sqrt(Math.max(LINKAGE_LENGTH_METERS_SQ - (deltaY * deltaY), 0f));

        return collectorPinZ - deltaZ - EXPANSION_PIN.z;
    }

    @Override
    public void simulationPeriodic(int subFrame) {

        // set collecter angle, max angle is postive from zero, so a zero input will
        // move the collector forward the full extent
        Angle collectorAngle = collectorPivotPositionSupplier.get();
        float pivotAngle = (float) COLLECTOR_MAX_ANGLE.minus(collectorAngle).in(Radians);
        collectorRollers.setRotation(pivotAngle, COLLECTOR_PIVOT);

        // set collector speed
        AngularVelocity collectorVelocity = collectorRollerVelocitySupplier.get();
        collectorRollers.setVelocity((float) collectorVelocity.in(RadiansPerSecond));
        Logger.recordOutput("Sim/CollectorVelocity", collectorVelocity.in(RevolutionsPerSecond));

        // set hopper speed
        float hopperVelocity = (float) hopperRollerVelocitySupplier.get().in(RadiansPerSecond);
        hopperRollers.setVelocity(hopperVelocity);
        Logger.recordOutput("Sim/HopperVelocity", hopperRollerVelocitySupplier.get().in(RevolutionsPerSecond));

        // set indexer speed
        float indexerVelocity = (float) indexerRollerVelocitySupplier.get().in(RadiansPerSecond);
        indexerRollers.setVelocity(indexerVelocity);
        Logger.recordOutput("Sim/IndexerVelocity", indexerRollerVelocitySupplier.get().in(RevolutionsPerSecond));
        
        // set shooter hood angle
        float shooterHoodAngle = (float) shooterHoodAngleSupplier.get().in(Radians);
        shooterMoveableHood.setRotation(shooterHoodAngle, SHOOTER_PIVOT, Vector3f.UNIT_X);

        // set wall position for moveable hopper walls
        float expansionPosition = calculateExpansionPosition(pivotAngle);
        expandingWalls.setLocation(new Vector3f(0, 0, expansionPosition));

        // set shooter speed
        float shooterVelocity = (float) shooterRollerVelocitySupplier.get().in(RadiansPerSecond);
        shooterRollers.setVelocity(shooterVelocity);
        Logger.recordOutput("Sim/ShooterVelocity", shooterRollerVelocitySupplier.get().in(RevolutionsPerSecond));

        // deploy/retract intakes and intake fuel based on collector angle and roller speed
        processIntake(collectorAngle, collectorVelocity);

        // update physics
        physicsSpace.update(0.02f);

        // check for discharged fuel
        adjustFuelBoundingBox(expansionPosition);
        dischargeFuel();

        // publish to AdvantageScope
        publishFuelLocations();
    }
    
    private void adjustFuelBoundingBox(float expansionPosition) {

        float frontAdjustment = (expansionPosition - EXPANSION_ZERO)/2f;

        fuelBoundingBox.setCenter(new Vector3f(INITIAL_BOUNDING_BOX_CENTER.x, INITIAL_BOUNDING_BOX_CENTER.y, INITIAL_BOUNDING_BOX_CENTER.z + frontAdjustment));
        fuelBoundingBox.setXExtent(INITIAL_BOUNDING_BOX_EXTENTS.x);
        fuelBoundingBox.setYExtent(INITIAL_BOUNDING_BOX_EXTENTS.y);
        fuelBoundingBox.setZExtent(INITIAL_BOUNDING_BOX_EXTENTS.z + frontAdjustment);
    }

    private void processIntake(Angle collectorAngle, AngularVelocity collectorVelocity) {
        
        if (collectorAngle.lt(DEPLOYED_COLLECTOR_ANGLE)) {

            if (collectorVelocity.gt(MIN_INTAKE_VELOCITY)) {
                // stops pushing fuel
                collectorFullWidth.stopIntake(); 
                for (IntakeSimulation intakeSimulation : intakeSimulations) {
                    // starts collecting fuel
                    intakeSimulation.startIntake(); 
                }
            } else {
                collectorFullWidth.startIntake(); // pushes fuel
                for (IntakeSimulation intakeSimulation : intakeSimulations) {
                    // doesn't collect fuel
                    intakeSimulation.stopIntake();
                }
            }
        } else {
            collectorFullWidth.stopIntake(); // stops pushing fuel
            for (IntakeSimulation intakeSimulation : intakeSimulations) {
                intakeSimulation.stopIntake(); // stops collecting fuel
            }
        }

        for (IntakeSimulation intakeSimulation : intakeSimulations) {
            if (intakeSimulation.obtainGamePieceFromIntake()) {
                Vector2 gamePiecePosition = intakeSimulation.getShape().getCenter();
                addFuel(new Vector3f((float)gamePiecePosition.y, FUEL_HEIGHT_AT_INTAKE, (float)gamePiecePosition.x));
            }
        }
    }

    public void loadFuelForAuto() {
        addFuel(LEFT_OUTER_FRONT_FUEL);
        addFuel(LEFT_INNER_FRONT_FUEL);
        addFuel(RIGHT_INNER_FRONT_FUEL);
        addFuel(RIGHT_OUTER_FRONT_FUEL);
        addFuel(LEFT_MIDDLE_FUEL);
        addFuel(RIGHT_MIDDLE_FUEL);
        addFuel(LEFT_BACK_FUEL);
        addFuel(RIGHT_BACK_FUEL);
    }
    
    public void dischargeFuel() {

        List<PhysicsRigidBody> dischargedFuel = new ArrayList<>();
       
        for(PhysicsRigidBody fuelBody : fuelBodies) {
            Vector3f location = fuelBody.getPhysicsLocation(null);
            if (!fuelBoundingBox.contains(location)) {
                dischargedFuel.add(fuelBody);
            }
        }

        for (PhysicsRigidBody fuelBody : dischargedFuel) {
            Vector3f location = fuelBody.getPhysicsLocation(null);
            Vector3f velocity = fuelBody.getLinearVelocity(null);
            dischargeFuel(location, velocity);

            physicsSpace.removeCollisionObject(fuelBody);
            fuelBodies.remove(fuelBody);
        }
    }

    private void dischargeFuel(Vector3f location, Vector3f velocity) {
        
        // robot location and velocities
        Pose2d robotPose = arena.getRobotPose();
        Translation2d robotLocation = robotPose.getTranslation();
        Rotation2d robotHeading = robotPose.getRotation();
        ChassisSpeeds robotVelocities = arena.getRobotChassisSpeeds();
        
        // discharge offsets
        Translation2d dischargeLocation = new Translation2d(location.z, location.x);
        Distance dischargeHeight = Meters.of(location.y);

        // derive projectile direction/speed from velocity vector (robot frame has +Z forward, +X right)
        Translation2d fuelHorizontalVelocity = new Translation2d(velocity.z, -velocity.x).rotateBy(robotHeading);
        double horizontalSpeed = fuelHorizontalVelocity.getNorm();
        Rotation2d dischargeYaw = horizontalSpeed < 1e-6 ? Rotation2d.fromDegrees(0) : fuelHorizontalVelocity.getAngle();
        Angle dischargePitch = Radians.of(Math.atan2(velocity.y, horizontalSpeed));

        LinearVelocity dischargeVelocity = MetersPerSecond.of(velocity.length());

        RebuiltFuelOnFly fuel = new RebuiltFuelOnFly(
                robotLocation,
                dischargeLocation,
                robotVelocities,
                dischargeYaw,
                dischargeHeight,
                dischargeVelocity,
                dischargePitch);

        arena.addGamePieceProjectile(fuel);
    }

    private void publishFuelLocations() {

        List<Pose3d> fuels = arena.getGamePiecesByType(FUEL_TYPE).stream()
        .map(GamePiece::getPose3d)
        .collect(Collectors.toList());

        Pose3d robotPose3d = new Pose3d(arena.getRobotPose());
        for(PhysicsRigidBody fuelBody : fuelBodies) {
            Vector3f location = fuelBody.getPhysicsLocation(null);
            fuels.add(getFuelPose(location, robotPose3d));
        }
        Logger.recordOutput("Sim/Fuels", fuels.toArray(Pose3d[]::new));
    }

     private Pose3d getFuelPose(Vector3f fuelLocation, Pose3d robotPose3d) {
        // Convert from hopper coordinates to robot coordinates
        Translation3d robotRelative = new Translation3d(fuelLocation.z, -fuelLocation.x, fuelLocation.y);

        // Transform to field coordinates: rotate by robot heading, then add robot position
        return new Pose3d(robotPose3d.getTranslation().plus(robotRelative.rotateBy(robotPose3d.getRotation())), new Rotation3d());
    }
}