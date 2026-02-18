# CameraMountEstimation Usage Guide

This guide explains how to use the `CameraMountEstimation` class in the `org.tahomarobotics.robot.vision` package to estimate and update camera mount positions on your robot using AprilTag vision data and SmartDashboard.

## Overview

`CameraMountEstimation` provides utilities to:
- Estimate the physical position and orientation of a camera relative to the robot chassis using AprilTag detections.
- Interact with SmartDashboard to input real-world measurements and trigger estimation or update actions.
- Store and retrieve estimated camera mount positions for use in your robot code.

## Measurement Reference & Definitions (What to Measure and From Where)

**All measurements are taken from the center of the AprilTag to the center of the robot chassis (the chassis is the reference point for these measurements).**

The axes and angles are defined from the tag's perspective:

- **Out from Tag (Meters):**
  - The straight-line distance from the tag's center to the robot chassis center, measured perpendicular to the tag's face (along the tag's +X axis).
  - *How to measure:* Stand facing the tag. Measure from the tag's center straight out (perpendicular to the tag face) to the center of the robot chassis (not at an angle).

- **Left of Tag (Meters):**
  - The distance from the tag's center to the robot chassis center, measured to the left from the tag's perspective (along the tag's +Y axis).
  - *How to measure:* Stand facing the tag. Measure from the tag's center to your left to the center of the robot chassis.

- **Chassis Height from Ground (Meters):**
  - The vertical distance from the ground to the center of the robot chassis (reference point).
  - *How to measure:* Use a tape measure from the floor to the chassis center (or reference point).

- **Tag Height from Ground (Meters):**
  - The vertical distance from the ground to the center of the tag.
  - *How to measure:* Use a tape measure from the floor to the tag's center.
  - *Note:* This value is for reference only and is not used in the transform math. The vision system already accounts for the tag's height in its pose calculations.

- **Actual Chassis Pose Heading compared to Tag (Degrees):**
  - The angle between the robot chassis's forward direction and the direction directly facing the tag.
  - *How to measure:*
    - If the robot chassis is facing directly at the tag (the front of the robot is pointed straight at the tag), this value is 0°.
    - If the robot is rotated to the left (counterclockwise) from facing the tag, the value is positive.
    - If the robot is rotated to the right (clockwise), the value is negative.
    - Imagine drawing a straight line from the robot chassis center to the tag. The heading is the angle you’d need to turn the robot from its current heading to point directly at the tag.

**Visual Reference:**
```
[Tag Face] ---> +X (Out from Tag)
   |
   v
  +Y (Left of Tag)

If the robot is here:      [Robot Chassis]
                             |
                             v
[Tag]-----------------------> (Out from Tag)
   |
   v
(Left of Tag)
```

**Summary Table:**
| Field Name                                 | What to Measure (From/To)                | How to Measure                                                      | Used in Math? |
|--------------------------------------------|------------------------------------------|---------------------------------------------------------------------|---------------|
| Actual Chassis Pose Out from Tag (Meters)  | Tag center → Chassis center (perpendicular)| Stand facing tag, measure straight out to chassis center            | Yes           |
| Actual Chassis Pose Left of Tag (Meters)   | Tag center → Chassis center (left)         | Stand facing tag, measure to your left to chassis center            | Yes           |
| Chassis Height from Ground (Meters)        | Floor → Chassis center                     | Tape measure from floor to chassis center                           | Yes           |
| Tag Height from Ground (Meters)            | Floor → Tag center                         | Tape measure from floor to tag center                               | No (reference)|
| Actual Chassis Pose Heading compared to Tag (Degrees) | Chassis heading → Tag direction           | 0° if chassis faces tag, positive left, negative right              | Yes           |

---

## Step-by-Step Camera Mount Estimation and Setting Process

1. **Initialize Estimation Controls**
   - In your robot code (e.g., `VisionSubsystem` constructor), call:
     ```java
     CameraMountEstimation.publishCameraMountEstimationCommands(applyEstimatedCameraOffsets, saveAppliedCameraOffsets);
     ```
   - This sets up SmartDashboard buttons and input fields for the estimation process.

2. **Input Real-World Measurements**
   - On SmartDashboard, enter the following values based on your robot's actual position relative to an AprilTag:
     - `Actual Chassis Pose Out from Tag (Meters)`
     - `Actual Chassis Pose Left of Tag (Meters)`
     - `Chassis Height from Ground (Meters)`
     - `Tag Height from Ground (Meters)` (for reference only)
     - `Actual Chassis Pose Heading compared to Tag (Degrees)`

3. **Trigger Estimation**
   - Press the `Estimate Camera Positions` button on SmartDashboard. This arms the system to estimate the camera mount the next time a valid AprilTag pose is detected.

4. **Automatic Estimation During Operation**
   - When your robot detects an AprilTag and processes a vision update (e.g., in `VisionSubsystem.processVisionMeasurement`), the following occurs:
     - `CameraMountEstimation.estimateMountPositions(pose)` is called.
     - If estimation is enabled, the system:
       - Reads your SmartDashboard measurements.
       - Retrieves the camera's pose relative to the tag from vision data.
       - Computes the transform from the camera to the robot chassis using only the chassis height (not tag height).
       - Stores the estimated mount position internally.
       - Disables further estimation until re-armed.

5. **Apply Estimated Values**
   - Press the `Update Camera Positions` button on SmartDashboard. This runs your provided logic (e.g., `applyEstimatedCameraOffsets`) to update the camera offset in your code. Typically, this will:
     - Retrieve the estimated mount pose using `CameraMountEstimation.getEstimatedMountPose(cameraName)`.
     - Set the camera's offset in your vision code, e.g.:
       ```java
       double[] offsetArray = CameraMountEstimation.getEstimatedMountPose(name);
       setCameraOffset(new Transform3d(
           new Translation3d(offsetArray[0], offsetArray[1], offsetArray[2]),
           new Rotation3d(offsetArray[3], offsetArray[4], offsetArray[5])));
       ```

6. **Save Estimated Values**
   - Press the `Save Camera Positions` button to persist the applied offsets (e.g., to Preferences or a file).

7. **Load/Use Estimated Values**
   - On robot startup, load the saved offsets and apply them to your camera configuration.

## Key Methods

### 1. `publishCameraMountEstimationCommands`

```java
CameraMountEstimation.publishCameraMountEstimationCommands(applyEstimatedCameraOffsets, saveAppliedCameraOffsets);
```

- **Purpose:** Publishes SmartDashboard commands and input fields for camera mount estimation.
- **Parameters:**
  - `applyEstimatedCameraOffsets`: Runnable to apply the estimated camera offsets to your robot's configuration.
  - `saveAppliedCameraOffsets`: Runnable to persist the applied camera offsets (e.g., to a file or network table).
- **SmartDashboard Controls:**
  - `Estimate Camera Positions`: Triggers estimation for all cameras.
  - `Update Camera Positions`: Runs the provided `applyEstimatedCameraOffsets` logic.
  - `Save Camera Positions`: Runs the provided `saveAppliedCameraOffsets` logic.
  - Input fields for real-world measurements:
    - `Actual Chassis Pose Out from Tag (Meters)`
    - `Actual Chassis Pose Left from Tag (Meters)`
    - `Chassis Height from Ground (Meters)`
    - `Tag Height from Ground (Meters)` (for reference)
    - `Actual Chassis Pose Heading compared to Tag (Degrees)`

### 2. `estimateMountPositions`

```java
CameraMountEstimation.estimateMountPositions(estimatedRobotPose);
```

- **Purpose:** Estimates the camera's position and orientation relative to the robot chassis based on AprilTag vision data and SmartDashboard inputs.
- **Parameters:**
  - `estimatedRobotPose`: A `Limelight.EstimatedRobotPose` object containing the camera and its pose estimation.
- **Behavior:**
  - Checks if estimation is enabled for the camera.
  - Reads real-world measurements from SmartDashboard.
  - Computes the transform from the camera to the robot chassis using only the chassis height.
  - Stores the result in an internal map for later retrieval.

### 3. `getEstimatedMountPose`

```java
CameraMountEstimation.getEstimatedMountPose(cameraName);
```

- **Purpose:** Retrieves the most recently estimated mount pose for a given camera.
- **Parameters:**
  - `cameraName`: The name of the camera.
- **Returns:**
  - A `double[]` array containing the camera's estimated position (x, y, z) and rotation (roll, pitch, yaw).

## Example Workflow

1. **Publish Commands:**
   - Call `publishCameraMountEstimationCommands` during robot initialization, passing appropriate Runnables for applying and saving offsets.
2. **Input Measurements:**
   - Use SmartDashboard to enter the actual robot pose relative to an AprilTag and the tag's height.
3. **Estimate:**
   - Press `Estimate Camera Positions` on SmartDashboard to enable estimation for the next AprilTag update.
   - When a new AprilTag pose is detected, `estimateMountPositions` will compute and store the estimated mount position.
4. **Apply/Save:**
   - Use `Update Camera Positions` and `Save Camera Positions` buttons to apply and persist the estimated offsets as needed.
5. **Retrieve:**
   - Use `getEstimatedMountPose(cameraName)` to access the estimated mount pose in your code.

## Notes
- Ensure that the camera names used match those expected by the system (e.g., `VisionConstants.ANGLED_CAMERA.name()`).
- The estimation process assumes accurate real-world measurements are provided via SmartDashboard.
- The class uses WPILib geometry classes (`Pose2d`, `Pose3d`, `Transform3d`, etc.) for all calculations.

---

For further details, refer to the source code in `src/main/java/org/tahomarobotics/robot/vision/CameraMountEstimation.java`.
