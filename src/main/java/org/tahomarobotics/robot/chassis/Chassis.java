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
package org.tahomarobotics.robot.chassis;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.wpilibj.DriverStation.*;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Blue;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
import static org.tahomarobotics.robot.chassis.ChassisConstants.*;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.ArrayList;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.tahomarobotics.robot.FieldConstants;
import org.tahomarobotics.robot.chassis.ChassisSubsystem.AimingMode;
import org.tinylog.Logger;

public class Chassis implements AutoCloseable {

  // number of times the auto path warmup replays
  private static final int AUTO_WARMUP_ITERATIONS = 3;

  final ChassisSubsystem chassis;

  final Trigger isAiming;
  final Trigger isAtShootingAngle;
  final Trigger isAimingInPassingMode;

  public Chassis() {
    this(new ChassisSubsystem());
  }

  Chassis(ChassisSubsystem chassis) {
    this.chassis = chassis;

    // PathPlanner expects suppliers/consumers; don't call these methods eagerly.
    AutoBuilder.configure(
        chassis::getPose,
        chassis::dummy,
        chassis::getSpeeds,
        chassis::autoDrive,
        new PPHolonomicDriveController(
            ChassisConstants.TRANSLATION_PID, ChassisConstants.ROTATION_PID),
        ChassisConstants.PP_RobotConfig,
        () -> getAlliance().orElse(Blue) == Red,
        chassis);

    isAiming = new Trigger(chassis::isAiming);
    isAtShootingAngle = new Trigger(chassis::isAtShootingAngle);
    isAimingInPassingMode = new Trigger(chassis::isAimingInPassingMode);
  }

  public void bindTeleopDrive(
      DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier rotate) {
    // This command won't be able to run any motors while disabled, but if it doesn't run while
    // disabled it doesn't get passed off correctly after autonomous.
    chassis.setDefaultCommand(
        chassis
            .run(
                () ->
                    chassis.drive(
                        new ChassisSpeeds(
                            // x velocity
                            desensitizePowerBased(
                                    -forward.getAsDouble(), CONTROLLER_TRANSLATIONAL_SENSITIVITY)
                                * ChassisConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                            // y velocity
                            desensitizePowerBased(
                                    -strafe.getAsDouble(), CONTROLLER_TRANSLATIONAL_SENSITIVITY)
                                * ChassisConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                            // angular velocity
                            desensitizePowerBased(
                                    -rotate.getAsDouble(), CONTROLLER_ROTATIONAL_SENSITIVITY)
                                * ChassisConstants.MAX_ANGULAR_VELOCITY.in(RadiansPerSecond))))
            .withName("Chassis::TeleopDrive")
            .ignoringDisable(true));
  }

  public Command aimChassis(BooleanSupplier isPassing, BooleanSupplier isBackward) {
    return Commands.startRun(
            () -> chassis.resetProfiledPIDController(),
            () -> {
              AimingMode mode;
              if (isBackward.getAsBoolean()) {
                mode = AimingMode.HUB_BACKWARDS;
              } else if (isPassing.getAsBoolean()) {
                mode = getPassingSide(getPose());
              } else {
                mode = AimingMode.HUB;
              }
              chassis.setAimingMode(mode);
            })
        .finallyDo(() -> chassis.setAimingMode(AimingMode.NO_AIM))
        .withName("Aim Chassis");
  }

  /**
   * Gets whether to aim chassis at depot or outpost side in passing mode
   *
   * @param robotPose the current pose of the robot
   * @return passing mode based on whether the robot is on depot or outpost side
   */
  public static AimingMode getPassingSide(Pose2d robotPose) {
    return robotPose.getY() > FieldConstants.WIDTH_CENTER_LINE
        ? AimingMode.PASS_TOP
        : AimingMode.PASS_BOTTOM;
  }

  public Command autoAimChassis(BooleanSupplier isPassing) {
    return aimChassis(() -> false, () -> false)
        .raceWith(
            Commands.run(() -> chassis.drive(new ChassisSpeeds()))
                .withName("Auto Aim Chassis Hold Still"))
        .withName("Auto Aim Chassis");
  }

  public Command xSwerve() {
    return chassis
        .run(() -> chassis.setControl(new SwerveRequest.SwerveDriveBrake()))
        .withName("Chassis::XSwerve");
  }

  public Command zeroHeading() {
    return Commands.runOnce(chassis::zeroHeading).withName("Zero Chassis Heading");
  }

  public Command disableAimingInPassingMode() {
    return Commands.runOnce(chassis::disableAimingInPassingMode)
        .withName("Disable Aiming In Passing Mode");
  }

  public Command enableAimingInPassingMode() {
    return Commands.runOnce(chassis::enableAimingInPassingMode)
        .withName("Enable Aiming In Passing Mode");
  }

  public Trigger isAiming() {
    return isAiming;
  }

  public Trigger isAtShootingAngle() {
    return isAtShootingAngle;
  }

  public Trigger isAimingInPassingMode() {
    return isAimingInPassingMode;
  }

  public Command alignSwerves(Trigger complete) {
    return new FunctionalCommand(
            chassis::initAlign, () -> {}, chassis.finishAlign(), complete, chassis)
        .ignoringDisable(true)
        .withName("Align Swerves");
  }

  public void close() {
    chassis.close();
  }

  public ChassisSimulation getSimulation() {
    return chassis.getSimulation();
  }

  public void addVisionPositionMeasurement(
      Pose2d pose, double timestampSeconds, Vector<N3> stdDevs) {
    chassis.addVisionPositionMeasurement(pose, timestampSeconds, stdDevs);
  }

  public Rotation2d getChassisHeading() {
    return chassis.getChassisHeading();
  }

  public Pose2d getPose() {
    return chassis.getPose();
  }

  public Pose2d getSOTMAdjustedPose() {
    return chassis.getSOTMAdjustedPose();
  }

  public ChassisSpeeds getSpeeds() {
    return chassis.getSpeeds();
  }

  public Trigger isStopped() {
    return new Trigger(chassis::isStopped);
  }

  /**
   * returns a reset pose command where an auto can initialize it position at the starting point on
   * the field
   */
  public Command resetRobotPose(Pose2d pose) {
    return Commands.runOnce(() -> chassis.resetPose(pose))
        .ignoringDisable(true)
        .withName("chassis::resetRobotPose");
  }

  public void init() {
    CommandScheduler.getInstance().schedule(pathPlannerWarmup());
    preloadAutoLogKeys();
  }

  private Command pathPlannerWarmup() {
    return FollowPathCommand.warmupCommand().withName("chassis::pathPlannerWarmup");
  }

  /**
   * Replays FollowPathCommand while disabled, with the drive output routed into
   * ChassisSubsystem::warmupAutoDrive so nothing reaches the drivetrain.
   *
   * @param path the path to replay, loaded ahead of time so no file IO happens
   */
  public Command autoWarmupCommand(PathPlannerPath path) {
    Command[] warmups = new Command[AUTO_WARMUP_ITERATIONS];
    for (int i = 0; i < AUTO_WARMUP_ITERATIONS; i++) {
      warmups[i] =
          new FollowPathCommand(
                  path,
                  chassis::getPose,
                  chassis::getSpeeds,
                  chassis::warmupAutoDrive,
                  new PPHolonomicDriveController(
                      ChassisConstants.TRANSLATION_PID, ChassisConstants.ROTATION_PID),
                  ChassisConstants.PP_RobotConfig,
                  () -> getAlliance().orElse(Blue) == Red)
              .ignoringDisable(true)
              .withName("chassis::autoWarmupIteration");
    }
    return Commands.sequence(warmups).ignoringDisable(true).withName("chassis::autoWarmup");
  }

  /** Publishes the log keys ahead of time so auto doesn't stall */
  private void preloadAutoLogKeys() {
    org.littletonrobotics.junction.Logger.recordOutput("Auto Speeds", new ChassisSpeeds());
    org.littletonrobotics.junction.Logger.recordOutput(
        "Chassis/Aiming Target Pose", chassis.getAimingTargetPose());

    org.littletonrobotics.junction.Logger.recordOutput(
        "Chassis/Aiming Target Heading", Degrees.zero());
  }

  public Command pathCommand(
      String pathName, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses) {
    return pathCommand(pathName, startingPoints, pathPoses, false)
        .withName("Path Command" + pathName);
  }

  public Command pathCommand(
      String pathName,
      ArrayList<Pose2d> startingPoints,
      ArrayList<Pose2d> pathPoses,
      boolean mirrored) {
    try {
      PathPlannerPath path =
          mirrored
              ? PathPlannerPath.fromPathFile(pathName).mirrorPath()
              : PathPlannerPath.fromPathFile(pathName);

      if (startingPoints != null && startingPoints.isEmpty()) {
        Pose2d startPose = path.getStartingHolonomicPose().orElse(new Pose2d());
        startingPoints.add(startPose);
      }

      if (pathPoses != null) {
        com.pathplanner.lib.trajectory.PathPlannerTrajectory traj =
            path.generateTrajectory(
                new ChassisSpeeds(),
                path.getStartingHolonomicPose()
                    .map(edu.wpi.first.math.geometry.Pose2d::getRotation)
                    .orElse(new edu.wpi.first.math.geometry.Rotation2d()),
                ChassisConstants.PP_RobotConfig);
        traj.getStates().forEach(s -> pathPoses.add(s.pose));
      }

      return AutoBuilder.followPath(path).withName("Follow Path" + pathName);
    } catch (Exception e) {
      Logger.error("Failed to load path {} with error {}", pathName, e);
      return Commands.waitSeconds(0.1);
    }
  }

  public Command resetPoseCommand(PathPlannerPath path) {
    return Commands.runOnce(
            () -> {
              Logger.info("Resetting Starting Point: " + path.name);
              Pose2d finalStartingPose =
                  (getAlliance().orElse(Blue) == Red)
                      ? FlippingUtil.flipFieldPose(path.getStartingHolonomicPose().get())
                      : path.getStartingHolonomicPose().get();
              chassis.resetPose(finalStartingPose);
            })
        .withName("Reset Starting Points" + path.name);
  }

  public void enableCurrentLimits() {
    chassis.setSupplyCurrentLimitEnabled(true);
  }

  /**
   * Applies a controller deadband to an input value, then raises that value to the input power to
   * decrease it (a number less than 1 to a power greater than 1 will get smaller).
   *
   * @param value a double from -1.0 to 1.0, likely from a joystick axis
   * @param power the power that the value will be raised to. Values should be greater than 1.0,
   *     with larger values being more desensitized (likely won't be much greater than 2.0)
   * @return a double from -1.0 to 1.0 that will be less than value (or equal to it if value was at
   *     -1.0 or 1.0)
   */
  private double desensitizePowerBased(double value, double power) {
    value = MathUtil.applyDeadband(value, CONTROLLER_DEADBAND);
    value = Math.pow(Math.abs(value), power) * Math.signum(value);
    return value;
  }

  public Distance getDistanceToTarget() {
    return Meters.of(
        chassis
            .getPose()
            .getTranslation()
            .getDistance(chassis.getAimingTargetPose().getTranslation()));
  }

  public void removeDefaultCommand() {
    chassis.removeDefaultCommand();
  }

  public Trigger createTrenchProtectionTrigger() {
    return chassis.createTrenchProtectionTrigger();
  }

  public Trigger isOnScoringSide() {
    return new Trigger(() -> FieldConstants.isOnScoringSide(chassis.getPose()));
  }

  public Field2d getElasticFieldVisualizer() {
    return chassis.getElasticFieldVisualizer();
  }
}
