/*
 * MIT License
 *
 * Copyright (c) 2025 Bear Metal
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

import java.util.Optional;
import java.util.function.DoubleSupplier;

import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.util.GeometryUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.proto.Geometry2D;
import edu.wpi.first.math.proto.Geometry3D;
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
import edu.wpi.first.math.controller.HolonomicDriveController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class Chassis implements AutoCloseable {

    private final ChassisSubsystem chassis;

    private final SwerveRequest.ApplyRobotSpeeds applyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();

    public Chassis() {
        this(new ChassisSubsystem());
    }

    Chassis(ChassisSubsystem chassis) {
        this.chassis = chassis;

        // Load robot config from the PathPlanner GUI settings.


        // PathPlanner expects suppliers/consumers; don't call these methods eagerly.
        AutoBuilder.configure(
                chassis::getPose,
                chassis::resetPose,
                chassis::getSpeeds,
                (speeds, feedforwards) ->
                        chassis.setControl(applyRobotSpeeds
                                .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                                .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                                .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())),
                new PPHolonomicDriveController(new PIDConstants(10), new PIDConstants(7)),
                ChassisConstants.PP_RobotConfig,
                () ->  DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red,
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
        return Commands.runOnce(() -> chassis.resetPose(pose))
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

    public Command followPathCommand(String pathName) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
            Logger.info("Running path: " + pathName);
            Pose2d startingPose = path.getStartingHolonomicPose().get();
            if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
                startingPose = FlippingUtil.flipFieldPose(path.getStartingHolonomicPose().get());
            };

            chassis.resetPose(startingPose);


            return new FollowPathCommand(
                    path,
                    chassis::getPose,
                    chassis::getSpeeds,
                    (speeds, feedforwards) -> chassis.setControl(applyRobotSpeeds.withSpeeds(speeds)),
                    new PPHolonomicDriveController(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
                    ChassisConstants.PP_RobotConfig,
                    () -> DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red,
                    chassis);
        } catch (Exception e) {
            DriverStation.reportError("ERROR: " + e.getMessage(), e.getStackTrace());
            Logger.info("ERROR: " + e.getMessage(), e.getStackTrace());
            return Commands.none();
        }
    }
}
