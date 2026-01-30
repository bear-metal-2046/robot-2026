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
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Blue;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
import static edu.wpi.first.wpilibj2.command.Commands.runOnce;

import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.tinylog.Logger;

import com.ctre.phoenix6.Utils;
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
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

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
                () ->  DriverStation.getAlliance().orElse(Blue) == Red,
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

    public Command headingControlDrive(DoubleSupplier forward, DoubleSupplier strafe, Pose2d pose2d) {
        final var maxSpeed = ChassisConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond);

        final var request = new SwerveRequest.FieldCentricFacingAngle()
                .withDeadband(maxSpeed * 0.1)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

        Optional<DriverStation.Alliance> alliance = DriverStation.getAlliance();
        if (alliance.equals(Red)) {

        } else if (alliance.equals(Blue)) {

        } else {

        }
                return chassis.run(() -> chassis
                        .setControl(request
                                .withVelocityX(-forward.getAsDouble())
                                .withVelocityY(-strafe.getAsDouble())
                                .withTargetDirection(new Rotation2d(
                                        //do calculations here to find the angle to face
                                ))
                                .withHeadingPID(0, 0, 0)
                        ));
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
        chassis.setVisionMeasurementStdDevs(stdDevs);
        // Time in Networktables (where the position estimation time comes from) is recorded in FPGA time,
        // while the CTRE Swerve pose estimator uses current time, so we have to convert to current time here.
        // See https://www.chiefdelphi.com/t/ctre-swerve-addvisionmeasurment-having-no-effect/482024/5
        chassis.addVisionMeasurement(pose, Utils.fpgaToCurrentTime(timestampSeconds));
    }

    public Pose2d getPose() {
        return chassis.getState().Pose;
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

    public Command getDriveSysIdQuasistatic(SysIdRoutine.Direction direction) {
        return chassis.driveSysID.quasistatic(direction);
    }

    public Command getDriveSysIdDynamic(SysIdRoutine.Direction direction) {
        return chassis.driveSysID.dynamic(direction);
    }

    public Command getSteerSysIdQuasistatic(SysIdRoutine.Direction direction) {
        return chassis.steerSysID.quasistatic(direction);
    }

    public Command getSteerSysIdDynamic(SysIdRoutine.Direction direction) {
        return chassis.steerSysID.dynamic(direction);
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
                    () -> DriverStation.getAlliance().orElse(Blue) == Red,
                    chassis));
    }


    public Command resetPoseCommand(PathPlannerPath path) {
        Pose2d startingPose;
        Logger.info("Resetting Starting Point: " + path.name);
               startingPose = path.getStartingHolonomicPose().get();
               if (DriverStation.getAlliance().orElse(Blue) == Red) {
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
