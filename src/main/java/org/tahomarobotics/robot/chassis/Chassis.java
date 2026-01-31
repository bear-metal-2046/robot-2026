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

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.wpilibj.DriverStation.*;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Blue;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
import static edu.wpi.first.wpilibj2.command.Commands.runOnce;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.tahomarobotics.robot.FieldConstants;
import org.tinylog.Logger;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class Chassis implements AutoCloseable {

    final ChassisSubsystem chassis;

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
                new PPHolonomicDriveController(ChassisConstants.TRANSLATION_PID, ChassisConstants.ROTATION_PID),
                ChassisConstants.PP_RobotConfig,
                () ->  getAlliance().orElse(Blue) == Red,
                chassis);
    }

    public void bindTeleopDrive(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier rotate) {
        final var maxSpeed = ChassisConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond);
        final var maxRotateRate = ChassisConstants.MAX_ANGULAR_VELOCITY.in(RadiansPerSecond);

        final var request = new SwerveRequest.FieldCentric()
                .withDeadband(maxSpeed * 0.1)
                .withRotationalDeadband(maxRotateRate * 0.1)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

        chassis.setDefaultCommand(
                chassis.run(() -> chassis.setControl(request
                        .withVelocityX(-forward.getAsDouble() * maxSpeed)
                        .withVelocityY(-strafe.getAsDouble() * maxSpeed)
                        .withRotationalRate(-rotate.getAsDouble() * maxRotateRate))));

    }

    public Command headingControlDrive(DoubleSupplier forward, DoubleSupplier strafe, Trigger stop) {
        final var maxSpeed = ChassisConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond);

        final var request = new SwerveRequest.FieldCentricFacingAngle()
                .withDeadband(maxSpeed * 0.1)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

        Pose2d hubPose = (getAlliance().orElse(Blue) == Red)
                ? FieldConstants.RED_HUB_POSE
                : FieldConstants.BLUE_HUB_POSE;

                return chassis.run(() -> {
                    if (!stop.getAsBoolean()) {
                        chassis.setControl(request
                            .withVelocityX(-forward.getAsDouble() * maxSpeed)
                            .withVelocityY(-strafe.getAsDouble() * maxSpeed)
                            .withTargetDirection(hubPose.getTranslation().minus(chassis.getPose().getTranslation()).getAngle()
                                    .rotateBy(chassis.getOperatorPerspectiveForward()))
                            .withHeadingPID(ChassisConstants.HEADING_CONTROL_KP, ChassisConstants.HEADING_CONTROL_KI, ChassisConstants.HEADING_CONTROL_KD));
                    } else {
                        Commands.none();
                    }
                });
    }

    public Command alignSwerves(Trigger complete) {
        return new FunctionalCommand(
                chassis::initAlign,
                () -> {
                },
                chassis.finishAlign(),
                complete,
                chassis)
                .ignoringDisable(true);
    }

    public void close() {
        chassis.close();
    }


    public ChassisSimulation getSimulation() {
        return chassis.getSimulation();
    }

    public void addVisionPositionMeasurement(Pose2d pose, double timestampSeconds, Vector<N3> stdDevs) {
        chassis.addVisionPositionMeasurement(pose, timestampSeconds, stdDevs);   
    }

    public Pose2d getPose() {
        return chassis.getPose();
    }

    /**
     * returns a reset pose command where an auto can initialize it position at the
     * starting point on the field
     */
    public Command resetRobotPose(Pose2d pose) {
        return runOnce(() -> chassis.resetPose(pose))
                .ignoringDisable(true)
                .withName("chassis::resetRobotPose");
    }

    public void init() {
        CommandScheduler.getInstance().schedule(pathPlannerWarmup());
    }

    private Command pathPlannerWarmup() {
        return FollowPathCommand.warmupCommand()
                .withName("chassis::pathPlannerWarmup");
    }

    public Command pathCommand(String pathName) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
            return AutoBuilder.followPath(path);
            // return resetPoseCommand(path)
            //         .andThen(followPathCommand(path));
        } catch (Exception e) {
            Logger.error("Failed to load path: " + pathName + " with error {}", e);
            return Commands.waitSeconds(0.1);
        }
    }

    public Command followPathCommand(PathPlannerPath path) {
        Logger.info("Compiling path: " + path.name);
        return Commands.runOnce(() -> {
            // Log starting position, target end position, and all points along the path.
            Logger.info("Running path: " + path.name);
            org.littletonrobotics.junction.Logger.recordOutput("Path Points", Translation2d.struct, path.getAllPathPoints().stream().map(point -> point.position).toArray(Translation2d[]::new));
            org.littletonrobotics.junction.Logger.recordOutput("Path Starting Pose", path.getStartingHolonomicPose().orElseThrow());
            org.littletonrobotics.junction.Logger.recordOutput("Path Ending Pose", new Pose2d(path.getAllPathPoints().get(path.getAllPathPoints().size() - 1).position, path.getGoalEndState().rotation()));
        })
        .andThen(new FollowPathCommand(
                    path,
                    chassis::getPose,
                    chassis::getSpeeds,
                    chassis::autoDrive,
                    new PPHolonomicDriveController(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(4.0, 0.0, 0.0)),
                    ChassisConstants.PP_RobotConfig,
                    () -> getAlliance().orElse(Blue) == Red,
                    chassis));
    }


    public Command resetPoseCommand(PathPlannerPath path) {
        Pose2d startingPose;
        Logger.info("Resetting Starting Point: " + path.name);
               startingPose = path.getStartingHolonomicPose().get();
               if (getAlliance().orElse(Blue) == Red) {
                   startingPose = FlippingUtil.flipFieldPose(path.getStartingHolonomicPose().get());
               };
        Pose2d finalStartingPose = startingPose;
        Logger.info(finalStartingPose);
        return runOnce(() -> chassis.resetPose(finalStartingPose));
    }

    public void removeDefaultCommand() {
        chassis.removeDefaultCommand();
    }
}
