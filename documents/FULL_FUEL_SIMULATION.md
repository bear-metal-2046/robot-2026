Full Fuel Simulation Design
===========================

Purpose
-------
Document the intended behavior for the `FullFuelSimulation` system: a single 3D simulation that models every fuel ball as it travels from the collector through the hopper, indexer, and shooter, and synchronizes with MapleSim game pieces plus AdvantageScope visualizations. The goal is to retire the legacy `HopperGamePieceSimulation` and other piecemeal simulators inside `org.tahomarobotics.robot.sim` by consolidating their responsibilities here.

High-Level Flow
---------------
1. **Intake:** MapleSim detects fuel contacting the collector opening. When the collector is deployed and has positive velocity, MapleSim transfers that fuel into the 3D model at a spawn pose just inside the collector where the roller can engage it.
2. **Internal Transport:** The 3D physics model moves each fuel ball through the collector, hopper, indexer, and shooter using the local roller velocities, collector angle, and hood angle reported by the subsystem simulations.
3. **Ejection:** The shooter imparts exit velocity and pitch (set by shooter RPM and hood angle). Once the ball clears the shooter ghost plane, it exits the 3D space and is re-instantiated as a MapleSim game piece.
4. **Overflow / Reverse Handling:** Additional ghost planes detect fuel leaving the 3D volume because of hopper overflow or reverse collector motion; those fuel balls also get passed back to MapleSim.

Fuel Life Cycle
---------------
### Initialization
- On simulator startup seed eight fuel balls at stable poses inside the hopper path (matching the tuned positions used in the legacy `HopperGamePieceSimulation`). This prevents immediate bounces out of the shallow hopper geometry.

### Entry via Collector
- MapleSim hit detection is authoritative for contact at the front bumper.
- Collector must be **deployed** and command a **positive velocity** to accept new fuel.
- When conditions are met, MapleSim removes one of its fuel objects and the 3D model instantiates a ball just inside the collector roller contact patch so the roller can accelerate it inward on the next physics update.

### Motion Inside the Robot
- Physics core: continue using MapleSim / Dyn4j primitives to simulate rigid spheres interacting with roller surfaces and guide geometry.
- Roller inputs come from:
  - `CollectorSimulation` rotational velocity and current collector angle (to orient the intake path).
  - `HopperSimulation` roller speeds to move fuel vertically.
  - `IndexerSimulation` roller speeds to stage fuel before the shooter.
  - `ShooterSimulation` wheel velocities plus hood angle to compute muzzle velocity and elevation.
- Apply these angular velocities to their respective contact surfaces each `simulationPeriodic` tick so the balls experience realistic traction-driven acceleration.

### Exiting the 3D Volume
- **Shooter Exit Ghost:** Positioned just ahead of the flywheels. When a ball crosses from robot interior to this plane, remove it from the 3D sim and spawn the corresponding MapleSim projectile with the final exit pose and velocity.
- **Hopper Overflow Bounding Box:** Reuse the bounding-box logic from `HopperGamePieceSimulation` to detect balls that leave the permitted hopper volume (e.g., bouncing out the top). On detection, delete the ball from 3D space and inform MapleSim that the fuel re-enters the field environment using its instantaneous pose/velocity.
- **Collector Reverse Ghost:** Active only when collector velocity is negative. Place the plane at the collector mouth. Any ball crossing it while the intake is reversing is ejected from the 3D model and given back to MapleSim, preserving direction and speed to simulate spitting out balls.

SimulationPeriodic Responsibilities
----------------------------------
- Read subsystem state each loop:
  - Collector: angle + roller angular velocity.
  - Hopper/Indexer: individual roller angular velocities for staged segments.
  - Shooter: top/bottom wheel velocities and hood angle.
- Push these values into the 3D model so rollers and guide surfaces move correctly for the upcoming integration step.
- Step the physics world; update each fuel ball pose/velocity.
- Process all ghost triggers (shooter exit, hopper overflow, collector reverse) and resolve transfers to/from MapleSim accordingly.
- Publish the current set of ball poses to AdvantageScope via AdvantageKit logging channels so operators can visualize internal fuel flow in real time.

Integration Targets
-------------------
- Replace the former `HopperGamePieceSimulation`, `GamePieceSimulation`, and `ShooterGamePieceSimulation` classes once feature parity is met, noting that earlier documentation incorrectly referred to `GamePieceSimulation` when describing the hopper-specific logic.
- Maintain compatibility with existing logging topics and MapleSim interfaces so downstream tooling (e.g., AdvantageScope overlays, SysId scripts) continue to receive the same semantic data.
- Encapsulate MapleSim handoff logic (both directions) within `FullFuelSimulation` so external callers only interact via high-level methods like `simulationPeriodic()` and event hooks (e.g., `onCollectorHit`, `onShooterExit`).

Open Questions / Follow-Up
--------------------------
- Validate whether additional ghost volumes are needed for intermediate transfer points (e.g., jams clearing) or if the three described volumes cover all exit cases.
- Determine if the shooter exit should generate varying spin to MapleSim (top/bottom wheel differentials) or if pure linear velocity is sufficient.
- Confirm whether the seeded eight fuel balls should be configurable for different match scenarios or remain hard-coded for prototyping.
