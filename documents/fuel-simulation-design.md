# Fuel Handling Simulation Design Document

## Overview

This document describes the design for a comprehensive fuel (game piece) handling simulation system. The simulation covers the complete lifecycle of fuel from ground pickup through shooting, including:

- **Intake Simulation** - Ground pickup via collector
- **Hopper Simulation** - 3D physics-based fuel containment using JMonkeyEngine
- **Shooter Simulation** - Indexer contact through channel exit
- **Fuel-on-Fly** - Projectile physics after shooting

The design integrates with the existing MapleSim-based simulation framework while adding JMonkeyEngine for 3D hopper physics.

---

## Architecture Overview

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                           Field Simulation (MapleSim)                        │
│                                                                              │
│   ┌──────────────┐                                    ┌──────────────────┐  │
│   │ Fuel On      │◄───────────────────────────────────│ Fuel On Fly      │  │
│   │ Ground       │         (projectile lands)         │ (shot/overflow)  │  │
│   └──────┬───────┘                                    └────────▲─────────┘  │
│          │                                                     │            │
│          │ (robot drives over)                                 │            │
└──────────┼─────────────────────────────────────────────────────┼────────────┘
           │                                                     │
           ▼                                                     │
┌──────────────────────────────────────────────────────────────────────────────┐
│                              Robot Simulation                                 │
│                                                                              │
│  ┌────────────────────────────────────────────────────────────────────────┐ │
│  │                    INTAKE SIMULATION (Segmented)                        │ │
│  │  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐                   │ │
│  │  │ FarLeft  │ │ MidLeft  │ │ MidRight │ │ FarRight │                   │ │
│  │  │ Intake   │ │ Intake   │ │ Intake   │ │ Intake   │                   │ │
│  │  └────┬─────┘ └────┬─────┘ └────┬─────┘ └────┬─────┘                   │ │
│  │       │            │            │            │                          │ │
│  │  Consumes: Collector Deployment State, Collector Velocity               │ │
│  │  Supplies: Fuel objects with velocity and entry position                │ │
│  └───────┼────────────┼────────────┼────────────┼─────────────────────────┘ │
│          │            │            │            │                            │
│          ▼            ▼            ▼            ▼                            │
│  ┌────────────────────────────────────────────────────────────────────────┐ │
│  │                 HOPPER SIMULATION (JMonkeyEngine 3D)                    │ │
│  │                                                                         │ │
│  │   ┌─────────────────────────────────────────────────────────────────┐  │ │
│  │   │  Top Plane (overflow detection / dump-in reception)             │  │ │
│  │   └─────────────────────────────────────────────────────────────────┘  │ │
│  │   ┌─────┐                                               ┌─────┐        │ │
│  │   │     │    Fuel physics simulation (stacking,         │     │        │ │
│  │   │  L  │    rolling, collision)                        │  R  │        │ │
│  │   │  E  │                                               │  I  │        │ │
│  │   │  F  │         ○  ○  ○                               │  G  │        │ │
│  │   │  T  │      ○  ○  ○  ○  ○                            │  H  │        │ │
│  │   │     │   ○  ○  ○  ○  ○  ○  ○                         │  T  │        │ │
│  │   │  W  │  ════════════════════════════════════════     │     │        │ │
│  │   │  A  │  [Indexer Contact Zone - Bottom Floor]        │  W  │        │ │
│  │   │  L  │                                               │  A  │        │ │
│  │   │  L  │   ▼ CH1     ▼ CH2      ▼ CH3                  │  L  │        │ │
│  │   └─────┘   (Left)   (Center)   (Right)                 │  L  │        │ │
│  │             Shooter   Shooter    Shooter                └─────┘        │ │
│  │                                                                         │ │
│  │  Consumes: Indexer wheel velocities (per channel)                       │ │
│  │  Supplies: Contact notifications to shooter channels                    │ │
│  │  Notifies: Overflow events (fuel exits top plane)                       │ │
│  └────────────────────────────────────────────────────────────────────────┘ │
│                    │              │              │                           │
│                    ▼              ▼              ▼                           │
│  ┌────────────────────────────────────────────────────────────────────────┐ │
│  │                    SHOOTER SIMULATION (3 Channels)                      │ │
│  │                                                                         │ │
│  │   Channel 1 (Left)    Channel 2 (Center)    Channel 3 (Right)          │ │
│  │   ┌───────────────┐   ┌───────────────┐     ┌───────────────┐          │ │
│  │   │ [Indexer]─────│   │ [Indexer]─────│     │ [Indexer]─────│          │ │
│  │   │      │        │   │      │        │     │      │        │          │ │
│  │   │      ▼        │   │      ▼        │     │      ▼        │          │ │
│  │   │  [Shooter     │   │  [Shooter     │     │  [Shooter     │          │ │
│  │   │   Wheel]──────│   │   Wheel]──────│     │   Wheel]──────│          │ │
│  │   │      │        │   │      │        │     │      │        │          │ │
│  │   │      ▼        │   │      ▼        │     │      ▼        │          │ │
│  │   │   [Hood]──────│►  │   [Hood]──────│►    │   [Hood]──────│►         │ │
│  │   └───────────────┘   └───────────────┘     └───────────────┘          │ │
│  │                                                                         │ │
│  │  Consumes: Indexer velocity, Shooter wheel velocity, Hood angle         │ │
│  │  Supplies: Fuel-on-Fly objects (velocity, position, direction)          │ │
│  └────────────────────────────────────────────────────────────────────────┘ │
│                                                     │                        │
└─────────────────────────────────────────────────────┼────────────────────────┘
                                                      │
                                                      ▼
                                            Back to Field Simulation
```

---

## Component Specifications

### 1. Intake Simulation

The intake simulation models ground pickup of fuel through the collector mechanism.

#### 1.1 Segmented Intake Zones

The collector is divided into four zones to create realistic dynamics:

| Zone | Position | Field Coordinates (relative to robot) |
|------|----------|---------------------------------------|
| FarLeft | Left edge of collector | x: -CollectorWidth/2, y: CollectorOffset |
| MidLeft | Left-center | x: -CollectorWidth/4, y: CollectorOffset |
| MidRight | Right-center | x: +CollectorWidth/4, y: CollectorOffset |
| FarRight | Right edge | x: +CollectorWidth/2, y: CollectorOffset |

#### 1.2 Intake State Machine

```
                    ┌─────────────┐
                    │   IDLE      │
                    │ (Collector  │
                    │  retracted) │
                    └──────┬──────┘
                           │ Collector deployed
                           ▼
                    ┌─────────────┐
         ┌─────────│  READY      │─────────┐
         │         │ (Awaiting   │         │
         │         │   contact)  │         │
         │         └──────┬──────┘         │
         │                │ Fuel contact   │
         │                ▼                │
         │         ┌─────────────┐         │
         │         │ CAPTURING   │         │
         │         │ (Applying   │         │
         │         │  velocity)  │         │
         │         └──────┬──────┘         │
         │                │ Transfer       │
         │                ▼ complete       │
         │         ┌─────────────┐         │
         └─────────│ TRANSFERRED │─────────┘
                   │ (To hopper) │
                   └─────────────┘
```

#### 1.3 Interface Definition

```java
public interface IntakeSimulation {

    // === CONSUMERS (inputs from subsystems) ===

    /**
     * Current deployment state of the collector
     */
    void setCollectorDeployed(boolean deployed);

    /**
     * Collector roller velocity in radians/second
     * Positive = intaking direction
     */
    void setCollectorVelocity(double velocityRadPerSec);

    // === SUPPLIERS (outputs to hopper) ===

    /**
     * Subscribe to fuel transfer events from this intake zone
     * @param listener Called when fuel is captured and ready to enter hopper
     */
    void addFuelTransferListener(FuelTransferListener listener);

    /**
     * Data class for transferred fuel
     */
    record TransferredFuel(
        IntakeZone sourceZone,      // Which zone captured this fuel
        Translation2d entryPoint,   // Entry point on hopper in robot-relative coords
        Translation2d velocity      // Initial velocity vector (m/s)
    ) {}

    @FunctionalInterface
    interface FuelTransferListener {
        void onFuelTransferred(TransferredFuel fuel);
    }
}

public enum IntakeZone {
    FAR_LEFT,
    MID_LEFT,
    MID_RIGHT,
    FAR_RIGHT
}
```

#### 1.4 Physics Model

**Contact Detection:**
- Each zone has a rectangular detection region
- Uses MapleSim arena to check for fuel pieces within zone bounds
- Only active when collector is deployed

**Velocity Transfer:**
- Intake velocity applied to captured fuel: `v_fuel = k * collectorVelocity * rollerRadius`
- Direction is perpendicular to collector face (into robot)
- Zone position influences lateral velocity component

**Capture Timing:**
- Fuel capture takes `captureTime` seconds (configurable)
- During capture, fuel is removed from field simulation
- After capture, fuel is transferred to hopper simulation

---

### 2. Hopper Simulation

The hopper simulation uses JMonkeyEngine (headless mode) for 3D rigid body physics.

#### 2.1 Physical Structure

```
                    TOP VIEW
    ┌──────────────────────────────────────────┐
    │           Top Overflow Plane             │
    │  ┌────────────────────────────────────┐  │
    │  │      Dump-In Reception Area        │  │
    │  └────────────────────────────────────┘  │
    ├──────────────────────────────────────────┤
    │                                          │
    │   ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○        │
    │    ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○ ○         │
    │     (Fuel balls - physics bodies)        │
    │                                          │
    │  ┌────┬────────┬────────┬────────┐      │
    │  │    │  CH1   │  CH2   │  CH3   │      │
    │  │    │  exit  │  exit  │  exit  │      │
    └──┴────┴────────┴────────┴────────┴──────┘
              ▲          ▲          ▲
          Indexer    Indexer    Indexer
          Contact    Contact    Contact
           Zones      Zones      Zones

                   SIDE VIEW
         ┌─────────────────────────────┐
         │    Top Plane (z = hopperHeight)
         │  ┌───────────────────────┐  │
         │  │                       │  │
         │  │      ○  ○  ○          │  │
         │  │   ○  ○  ○  ○  ○       │  │
         │  │  ○  ○  ○  ○  ○  ○     │  │
         │  └───────────────────────┘  │
         │  ══════════════════════════ │ ◄─ Floor (z = 0)
         │        ▼     ▼     ▼        │
         │      [Indexer Wheels]       │
         └─────────────────────────────┘
```

#### 2.2 JMonkeyEngine Integration

```java
/**
 * Headless JMonkeyEngine application for hopper physics
 */
public class HopperPhysicsEngine {

    private final BulletAppState bulletAppState;
    private final PhysicsSpace physicsSpace;

    // Hopper geometry
    private final RigidBodyControl floor;
    private final RigidBodyControl leftWall;
    private final RigidBodyControl rightWall;
    private final RigidBodyControl frontWall;
    private final RigidBodyControl backWall;

    // Detection planes
    private final GhostControl topOverflowPlane;
    private final GhostControl topReceptionPlane;
    private final List<GhostControl> indexerContactZones;

    // Active fuel balls
    private final Map<Integer, FuelBody> fuelBodies;
}
```

#### 2.3 Hopper Interface

```java
public interface HopperSimulation {

    // === CONFIGURATION ===

    /**
     * Register intake entry points on the hopper
     */
    void registerIntakeEntryPoint(IntakeZone zone, Translation3d position);

    /**
     * Register shooter channel positions
     */
    void registerShooterChannel(int channelId, Translation3d position);

    // === CONSUMERS (inputs) ===

    /**
     * Add fuel entering from intake
     */
    void addFuelFromIntake(TransferredFuel fuel);

    /**
     * Add fuel dumped in from above (alliance station, human player)
     */
    void addFuelFromAbove(Translation3d position, Translation3d velocity);

    /**
     * Set indexer wheel velocity for a channel
     * This affects how fuel is pulled toward channel exits
     */
    void setIndexerVelocity(int channelId, double velocityRadPerSec);

    /**
     * Update robot orientation (affects gravity direction in hopper frame)
     */
    void setRobotPose(Pose2d robotPose);

    // === SUPPLIERS (outputs) ===

    /**
     * Subscribe to indexer contact events (fuel ready to exit to shooter)
     */
    void addIndexerContactListener(IndexerContactListener listener);

    /**
     * Subscribe to overflow events (fuel exits top of hopper)
     */
    void addOverflowListener(OverflowListener listener);

    // === QUERIES ===

    /**
     * Current fuel count in hopper
     */
    int getFuelCount();

    /**
     * Get positions of all fuel for visualization
     */
    List<Translation3d> getFuelPositions();

    // === EVENT TYPES ===

    record IndexerContactEvent(
        int channelId,
        int fuelId,
        Translation3d contactPosition,
        Translation3d fuelVelocity
    ) {}

    record OverflowEvent(
        int fuelId,
        Translation3d exitPosition,
        Translation3d exitVelocity
    ) {}

    @FunctionalInterface
    interface IndexerContactListener {
        void onIndexerContact(IndexerContactEvent event);
    }

    @FunctionalInterface
    interface OverflowListener {
        void onOverflow(OverflowEvent event);
    }
}
```

#### 2.4 Physics Behavior

**Fuel Properties:**
- Mass: ~0.27 kg (assuming foam ball)
- Radius: ~0.0635 m (5" diameter)
- Restitution: 0.6 (bouncy)
- Friction: 0.4

**Indexer Interaction:**
- Indexer wheels modeled as rotating cylinders
- Contact with fuel applies tangential force: `F = μ * N * sign(ω)`
- Pulls fuel toward channel exit based on wheel direction

**Overflow Detection:**
- Top plane ghost control detects fuel crossing threshold
- Overflow velocity calculated from fuel's current motion
- Fuel converted to FuelOnFly at overflow point

**Robot Orientation Effects:**
- Gravity vector rotated based on robot pitch/roll
- Tilting robot shifts fuel distribution
- Aggressive maneuvers can cause fuel to shift

---

### 3. Shooter Simulation

The shooter simulation handles fuel from indexer contact through channel exit.

#### 3.1 Channel Structure

```
    SHOOTER CHANNEL (side view)

    Hopper
      │
      ▼
    ┌─────────────┐
    │  Indexer    │ ◄─── Indexer wheel pulls fuel from hopper
    │  Wheel      │      Velocity determines feed rate
    └──────┬──────┘
           │
           ▼
    ┌─────────────┐
    │  Transport  │ ◄─── Fuel travels at indexer velocity
    │  Channel    │      Simple kinematic motion
    └──────┬──────┘
           │
           ▼
    ┌─────────────┐
    │  Shooter    │ ◄─── Shooter wheel contact
    │  Wheel      │      Applies exit velocity
    └──────┬──────┘
           │
           ▼
    ┌─────────────┐
    │    Hood     │ ◄─── Adjustable angle
    │   Angle     │      Determines exit trajectory
    └─────────────┘
           │
           ▼
      Exit Point
```

#### 3.2 Shooter Interface

```java
public interface ShooterSimulation {

    // === CONSUMERS (inputs) ===

    /**
     * Indexer velocity for this channel (rad/s)
     * Controls fuel feed rate through channel
     */
    void setIndexerVelocity(double velocityRadPerSec);

    /**
     * Shooter wheel velocity (rad/s)
     * Determines exit velocity of fuel
     */
    void setShooterWheelVelocity(double velocityRadPerSec);

    /**
     * Hood angle (radians from horizontal)
     * Determines exit trajectory angle
     */
    void setHoodAngle(double angleRad);

    /**
     * Receive fuel from hopper via indexer contact
     */
    void receiveFuelFromHopper(IndexerContactEvent event);

    /**
     * Current robot pose (for calculating field-relative exit)
     */
    void setRobotPose(Pose2d pose);

    // === SUPPLIERS (outputs) ===

    /**
     * Subscribe to fuel exit events
     */
    void addFuelExitListener(FuelExitListener listener);

    // === QUERIES ===

    /**
     * Is there fuel currently in this channel?
     */
    boolean hasFuelInChannel();

    /**
     * Position of fuel in channel (0 = indexer, 1 = exit)
     */
    double getFuelChannelPosition();

    // === EVENT TYPES ===

    record FuelExitEvent(
        int channelId,
        Translation3d fieldPosition,    // Exit point in field coordinates
        Translation3d fieldVelocity,    // Exit velocity in field coordinates
        double spinRate                 // Backspin from shooter wheel
    ) {}

    @FunctionalInterface
    interface FuelExitListener {
        void onFuelExit(FuelExitEvent event);
    }
}
```

#### 3.3 Velocity Calculations

**Channel Transit:**
```
transitTime = channelLength / (indexerVelocity * indexerWheelRadius)
```

**Exit Velocity Magnitude:**
```
v_exit = shooterWheelVelocity * shooterWheelRadius * slipFactor
```
Where `slipFactor` accounts for imperfect energy transfer (~0.85-0.95)

**Exit Direction (robot frame):**
```
direction = (cos(hoodAngle), 0, sin(hoodAngle))
```

**Field-Relative Transformation:**
```
v_field = robotRotation.rotateBy(v_robot) + robotVelocity
p_field = robotPosition + robotRotation.rotateBy(channelExitOffset)
```

---

### 4. Fuel-on-Fly Simulation

Handles projectile motion after fuel exits shooter or overflows from hopper.

#### 4.1 Interface

```java
public interface FuelOnFlySimulation {

    /**
     * Add fuel from shooter exit
     */
    void addFromShooter(FuelExitEvent event);

    /**
     * Add fuel from hopper overflow
     */
    void addFromOverflow(OverflowEvent event, Pose2d robotPose);

    /**
     * Update simulation (called each tick)
     * Returns list of fuel that landed on field
     */
    List<LandedFuel> update(double dt);

    /**
     * Get all active projectiles for visualization
     */
    List<FuelProjectile> getActiveProjectiles();

    // === DATA TYPES ===

    record FuelProjectile(
        int id,
        Translation3d position,
        Translation3d velocity,
        double spinRate
    ) {}

    record LandedFuel(
        int id,
        Translation2d fieldPosition,
        Translation2d velocity
    ) {}
}
```

#### 4.2 Physics Model

**Projectile Motion with Drag:**
```
a = g - (0.5 * ρ * Cd * A * v² / m) * v̂

Where:
  g  = gravity vector (0, 0, -9.81) m/s²
  ρ  = air density (~1.2 kg/m³)
  Cd = drag coefficient (~0.47 for sphere)
  A  = cross-sectional area (π * r²)
  m  = fuel mass
  v  = velocity magnitude
  v̂  = velocity unit vector
```

**Magnus Effect (optional, for spin):**
```
F_magnus = 0.5 * ρ * A * Cm * (ω × v)

Where:
  Cm = Magnus coefficient
  ω  = spin vector
```

**Landing Detection:**
- Fuel lands when z ≤ 0
- Convert to 2D field position
- Re-add to MapleSim arena as ground fuel

---

## Data Flow Summary

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                              DATA FLOW DIAGRAM                               │
└─────────────────────────────────────────────────────────────────────────────┘

SUBSYSTEM INPUTS                    SIMULATION                    OUTPUTS
─────────────────              ─────────────────              ─────────────────

Collector.isDeployed() ───────►┌─────────────────┐
                               │                 │
Collector.getVelocity() ──────►│    INTAKE       │
                               │   SIMULATION    │────► TransferredFuel
Robot.getPose() ──────────────►│   (per zone)    │
                               └─────────────────┘
                                       │
                                       ▼
                               ┌─────────────────┐
Indexer[1-3].getVelocity() ───►│                 │────► IndexerContactEvent
                               │    HOPPER       │
Robot.getPose() ──────────────►│   SIMULATION    │────► OverflowEvent
                               │  (JMonkeyEngine)│
Human player fuel dump ───────►│                 │────► getFuelPositions()
                               └─────────────────┘
                                       │
                    ┌──────────────────┼──────────────────┐
                    ▼                  ▼                  ▼
            ┌─────────────┐    ┌─────────────┐    ┌─────────────┐
            │  SHOOTER 1  │    │  SHOOTER 2  │    │  SHOOTER 3  │
Shooter1────►│   (Left)    │    │  (Center)   │◄────Shooter2
.getVel()   │             │    │             │    .getVel()
Hood1───────►│             │    │             │◄────Hood2
.getAngle() └─────────────┘    └─────────────┘    .getAngle()
                    │                  │                  │
                    ▼                  ▼                  ▼
                           FuelExitEvent
                                  │
                                  ▼
                          ┌─────────────────┐
                          │  FUEL-ON-FLY    │────► getActiveProjectiles()
                          │   SIMULATION    │
                          └─────────────────┘
                                  │
                                  ▼
                          ┌─────────────────┐
                          │  FIELD (MapleSim)│────► Fuel back on ground
                          └─────────────────┘
```

---

## Class Structure

```
org.tahomarobotics.robot.sim.fuel/
├── FuelSimulationOrchestrator.java      # Coordinates all fuel simulations
│
├── intake/
│   ├── IntakeSimulation.java            # Interface
│   ├── IntakeZone.java                  # Enum
│   ├── IntakeZoneSimulation.java        # Single zone implementation
│   └── SegmentedIntakeSimulation.java   # Manages all 4 zones
│
├── hopper/
│   ├── HopperSimulation.java            # Interface
│   ├── HopperPhysicsEngine.java         # JMonkeyEngine setup
│   ├── HopperSimulationImpl.java        # Implementation
│   ├── FuelBody.java                    # JME rigid body wrapper
│   └── HopperGeometry.java              # Physical dimensions
│
├── shooter/
│   ├── ShooterSimulation.java           # Interface
│   ├── ShooterChannelSimulation.java    # Single channel
│   └── MultiChannelShooterSimulation.java # Manages all 3 channels
│
├── projectile/
│   ├── FuelOnFlySimulation.java         # Interface
│   ├── FuelProjectile.java              # Projectile state
│   └── ProjectilePhysics.java           # Trajectory calculations
│
└── events/
    ├── TransferredFuel.java
    ├── IndexerContactEvent.java
    ├── OverflowEvent.java
    └── FuelExitEvent.java
```

---

## Integration with Existing Framework

### Extending AbstractSimulation

```java
public class FuelSimulationOrchestrator extends AbstractSimulation {

    private final SegmentedIntakeSimulation intake;
    private final HopperSimulationImpl hopper;
    private final MultiChannelShooterSimulation shooter;
    private final FuelOnFlySimulation projectiles;
    private final SimulatedArena arena;

    @Override
    public void simulationPeriodic() {
        // Log state for AdvantageScope
        Logger.recordOutput("Fuel/HopperCount", hopper.getFuelCount());
        Logger.recordOutput("Fuel/HopperPositions", hopper.getFuelPositions());
        Logger.recordOutput("Fuel/Projectiles", projectiles.getActiveProjectiles());
    }

    @Override
    public void update() {
        double dt = 0.002; // 2ms update rate

        // Update intake detection
        intake.update(dt, arena);

        // Step hopper physics
        hopper.update(dt);

        // Update shooter channels
        shooter.update(dt);

        // Update projectiles and check for landings
        List<LandedFuel> landed = projectiles.update(dt);
        for (LandedFuel fuel : landed) {
            arena.addGamePiece(/* convert to MapleSim fuel */);
        }
    }
}
```

### Registration in Main Simulation

```java
// In Simulation.java
public Simulation(ChassisSimulation chassis, VisionSimulation vision,
                  FuelSimulationOrchestrator fuel) {
    this.fuel = fuel;
    // ... existing code
}

private void update() {
    arena.simulationPeriodic();
    chassisSimulation.update();
    fuelSimulation.update();  // Add fuel simulation update
}
```

---

## Configuration Constants

```java
public class FuelSimulationConstants {

    // === INTAKE ===
    public static final double COLLECTOR_WIDTH = Units.inchesToMeters(24);
    public static final double COLLECTOR_OFFSET = Units.inchesToMeters(14); // From robot center
    public static final double CAPTURE_TIME = 0.15; // seconds
    public static final double INTAKE_EFFICIENCY = 0.85;

    // === HOPPER ===
    public static final double HOPPER_WIDTH = Units.inchesToMeters(18);
    public static final double HOPPER_DEPTH = Units.inchesToMeters(12);
    public static final double HOPPER_HEIGHT = Units.inchesToMeters(10);

    // === FUEL PHYSICS ===
    public static final double FUEL_MASS = 0.27; // kg
    public static final double FUEL_RADIUS = Units.inchesToMeters(2.5);
    public static final double FUEL_RESTITUTION = 0.6;
    public static final double FUEL_FRICTION = 0.4;

    // === SHOOTER ===
    public static final double CHANNEL_LENGTH = Units.inchesToMeters(8);
    public static final double SHOOTER_WHEEL_RADIUS = Units.inchesToMeters(2);
    public static final double SLIP_FACTOR = 0.9;

    // === PROJECTILE ===
    public static final double AIR_DENSITY = 1.2; // kg/m³
    public static final double DRAG_COEFFICIENT = 0.47;
}
```

---

## Visualization Support

### AdvantageScope Integration

All simulations will output data compatible with AdvantageScope 3D visualization:

```java
// In FuelSimulationOrchestrator.simulationPeriodic()

// Hopper fuel as 3D objects (robot-relative)
Logger.recordOutput("Fuel/Hopper/Positions",
    hopper.getFuelPositions().toArray(Translation3d[]::new));

// Projectiles in flight (field-relative)
Logger.recordOutput("Fuel/InFlight/Positions",
    projectiles.getActiveProjectiles().stream()
        .map(FuelProjectile::position)
        .toArray(Translation3d[]::new));

// Channel occupancy
for (int i = 0; i < 3; i++) {
    Logger.recordOutput("Fuel/Channel" + i + "/HasFuel",
        shooter.getChannel(i).hasFuelInChannel());
    Logger.recordOutput("Fuel/Channel" + i + "/Position",
        shooter.getChannel(i).getFuelChannelPosition());
}
```

---

## Implementation Phases

### Phase 1: Core Infrastructure
- [ ] Create package structure
- [ ] Define all interfaces
- [ ] Implement event system
- [ ] Set up JMonkeyEngine headless mode

### Phase 2: Intake Simulation
- [ ] Implement zone-based contact detection
- [ ] Add collector state integration
- [ ] Implement velocity transfer
- [ ] Test with ground fuel pickup

### Phase 3: Hopper Simulation
- [ ] Create JME physics space
- [ ] Implement hopper geometry (walls, floor)
- [ ] Add fuel rigid bodies
- [ ] Implement indexer contact zones
- [ ] Add overflow detection
- [ ] Add dump-in reception

### Phase 4: Shooter Simulation
- [ ] Implement channel mechanics
- [ ] Add indexer-to-shooter transfer
- [ ] Calculate exit trajectories
- [ ] Integrate hood angle

### Phase 5: Projectile Simulation
- [ ] Implement ballistic physics
- [ ] Add drag model
- [ ] Implement landing detection
- [ ] Re-integrate landed fuel to arena

### Phase 6: Integration & Testing
- [ ] Wire all components together
- [ ] Add AdvantageScope visualization
- [ ] Tune physics parameters
- [ ] Performance optimization

---

## Open Questions

1. **JMonkeyEngine vs dyn4j**: Should we use JMonkeyEngine (3D) for hopper physics or extend dyn4j (2D) with height approximation? JMonkeyEngine provides true 3D physics but adds dependency complexity.

2. **Update Rate**: Should hopper physics run at 2ms like chassis, or can it run at a lower rate (e.g., 20ms) for performance?

3. **Fuel Identity**: Should fuel maintain identity through the system (e.g., "fuel #42 picked up at location X, shot from channel 2")? Useful for debugging but adds complexity.

4. **Human Player Integration**: How should dump-in from human player be triggered? NetworkTables button? Automatic detection of robot position?

5. **Channel Assignment**: When fuel contacts indexer, how is it assigned to a specific channel? Nearest channel? Random? Physics-based?

---

## Dependencies

### New Dependencies Required

```groovy
// build.gradle additions
dependencies {
    // JMonkeyEngine (headless physics)
    implementation 'org.jmonkeyengine:jme3-core:3.6.1-stable'
    implementation 'org.jmonkeyengine:jme3-bullet:3.6.1-stable'
    implementation 'org.jmonkeyengine:jme3-bullet-native:3.6.1-stable'
}
```

### Existing Dependencies Used
- MapleSim (SimulatedArena, game piece management)
- WPILib (geometry, units, logging)
- AdvantageKit (Logger for visualization)

---

## Glossary

| Term | Definition |
|------|------------|
| **Fuel** | The 2026 game piece (5" diameter foam ball) |
| **Collector** | Intake mechanism that picks up fuel from ground |
| **Hopper** | Storage area that holds multiple fuel balls |
| **Indexer** | Wheels at bottom of hopper that feed fuel to shooters |
| **Channel** | Path from hopper through shooter to exit |
| **Hood** | Adjustable angle mechanism at shooter exit |
| **Fuel-on-Fly** | Fuel in ballistic trajectory after being shot |
| **Overflow** | Fuel that exits the open top of the hopper |

---

*Document Version: 1.0*
*Created: 2026-01-19*
*Status: Draft - Awaiting Review*
