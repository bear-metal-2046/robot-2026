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
package org.tahomarobotics.robot.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.FieldConstants;
import org.tahomarobotics.robot.shooter.ShooterSubsystem.ShooterMode;

import static edu.wpi.first.units.Units.*;

public class Shooter implements ShooterIF {
    private final ShooterSubsystem shooter;

    private boolean isUsingShotTable = true;
    private boolean isUsingBackwardsShootingVelocity = true;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;

        SmartDashboard.putData("Toggle Using Shot Table", Commands.runOnce(() -> {
            isUsingShotTable = !isUsingShotTable;
            SmartDashboard.putBoolean("Is Using Shot Table", isUsingShotTable);
        }).ignoringDisable(true));
        SmartDashboard.putNumber("Shooter Angle", 0);

        SmartDashboard.putData("Toggle Backwards Shooting Velocity", Commands.runOnce(() -> {
            isUsingBackwardsShootingVelocity = !isUsingBackwardsShootingVelocity;
            SmartDashboard.putBoolean("Is Using Backwards Shooting Velocity", isUsingBackwardsShootingVelocity);
        }).ignoringDisable(true));
        SmartDashboard.putNumber("Backwards Shot Velocity", 0);
    }


    private void idleBase() {
        shooter.setAngularVelocity(ShooterConstants.IDLE_VELOCITY);
        shooter.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE);
    }

    /**
     * A command that will prepare the shooter to fire when the indexer and hopper feed balls into it
     * @return A command that will aim and spin the shooter until some outside code disables it
     */
    public Command aimShooter(Supplier<Pose2d> predictedPoseSupplier, Supplier<Pose2d> poseSupplier) {
        return shooter.run(() -> {
            Pose2d predictedPose = predictedPoseSupplier.get();
            Pose2d pose = poseSupplier.get();
            Distance realDistance = getDistanceToHub(predictedPose);
            Distance distance = realDistance.plus(shooter.getDistanceFudge());
            Distance passingDistance = getPassingDistance(predictedPose);
            ShooterConstants.ShooterSolution solution;
            AngularVelocity passingVelocity = RotationsPerSecond.of(Math.min(
            ShooterConstants.PASSING_DEFAULT_SHOOTER_VELOCITY.in(RotationsPerSecond) + ShooterConstants.PASSING_VELOCITY_SCALE * passingDistance.in(Meters), 
                ShooterConstants.MAX_PASSING_VELOCITY.in(RotationsPerSecond)));
            
            if (FieldConstants.isOnPoachingSide(pose)) {
                passingVelocity = ShooterConstants.PASSING_POACHING_SHOOTER_VELOCITY;
            }

            if (shooter.getShooterMode() != ShooterMode.NO_AIM_BACKWARDS && shooter.getShooterMode() != ShooterMode.AIM_BACKWARDS) {
                updateShooterMode(pose);
            }

            if (shooter.getShooterMode() == ShooterMode.AIM_BACKWARDS) {
                solution = new ShooterConstants.ShooterSolution(
                        ShooterConstants.getShooterSolution(distance, true).velocity(),
                        ShooterConstants.HOOD_BACKWARDS_ANGLE
                );
            } else if (shooter.getShooterMode() == ShooterMode.NO_AIM_BACKWARDS) {
                solution = new ShooterConstants.ShooterSolution(
                        ShooterConstants.BACKWARDS_SHOT_SPEED,
                        ShooterConstants.HOOD_BACKWARDS_ANGLE
                );
            } else if (shooter.isPassing()) {
                solution = new ShooterConstants.ShooterSolution(
                        passingVelocity,
                        ShooterConstants.PASSING_HOOD_ANGLE);
            } else {
                solution = ShooterConstants.getShooterSolution(distance, false);
            }

            Angle targetHoodAngle = isUsingShotTable
                ? solution.hoodAngle()
                : Degrees.of(SmartDashboard.getNumber("Shooter Angle", 0));
            AngularVelocity targetVelocity = solution.velocity();

            shooter.setHoodAngle(targetHoodAngle);
            shooter.setAngularVelocity(targetVelocity);

            Logger.recordOutput("Shooter/AimingDistanceFeet", realDistance.in(Feet));
            Logger.recordOutput("Shooter/PassingDistance", passingDistance);
            Logger.recordOutput("Shooter/TargetHoodAngle", targetHoodAngle.in(Degrees));
            Logger.recordOutput("Shooter/TargetVelocityRPS", targetVelocity.in(RotationsPerSecond));
            Logger.recordOutput("Shooter/Predicted Hood Angle", solution.hoodAngle().in(Degrees)); // For tuning shot table
            Logger.recordOutput("Shooter/Is Using Shot Table", isUsingShotTable);

        }).finallyDo(this::idleBase)
        .withName("Aim Shooter");
    }

    public Command spinupShooter(Supplier<Pose2d> poseSupplier) {
        return Commands.run(() -> {
            Pose2d pose = poseSupplier.get();
            Distance distance = getDistanceToHub(pose);
            shooter.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE);
            shooter.setAngularVelocity(ShooterConstants.getShooterSolution(distance, false).velocity());
        });
    }

    public Trigger scoringSideTrigger(Supplier<Pose2d> poseSupplier) {
        return new Trigger(() -> FieldConstants.isOnScoringSide(poseSupplier.get()));
    }

    public Command shootBackwardsNoAim(Supplier<Pose2d> poseSupplier) {
        return Commands.runOnce(() -> shooter.setShooterMode(ShooterMode.NO_AIM_BACKWARDS))
            .andThen(aimShooter(poseSupplier, poseSupplier))
            .finallyDo(() -> updateShooterMode(poseSupplier.get()))
            .withName("Shoot Backwards");
    }

    public Command shootBackwardsWithAim(Supplier<Pose2d> poseSupplier) {
        return Commands.runOnce(() -> shooter.setShooterMode(ShooterMode.AIM_BACKWARDS))
            .andThen(aimShooter(poseSupplier, poseSupplier))
            .finallyDo(() -> updateShooterMode(poseSupplier.get()))
            .withName("Shoot Backwards");
    }

    public Command increaseFudgeCommand(){
        return Commands.runOnce(()-> shooter.increaseFudge(Inches.of(3)));
    }
    public Command decreaseFudgeCommand(){
        return Commands.runOnce(()-> shooter.decreaseFudge(Inches.of(3)));
    }

    public BooleanSupplier scoringSideSupplier(Pose2d pose) {
        return () -> FieldConstants.isOnScoringSide(pose);
    }

    private Distance getDistanceToHub(Pose2d pose) {
        Pose2d hubPose = getTargetHubPose();
        double distance = pose.getTranslation().getDistance(hubPose.getTranslation());
        return Meters.of(distance);
    }

    private Distance getPassingDistance(Pose2d pose) {
        Distance trenchLineX = FieldConstants.getTrenchLine();
        Distance distance = Meters.of(Math.abs(pose.getX() - trenchLineX.in(Meters)));
        return distance;
    }

    private Pose2d getTargetHubPose() {
        boolean isRedAlliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
                == DriverStation.Alliance.Red;
        return isRedAlliance ? FieldConstants.RED_HUB_POSE : FieldConstants.BLUE_HUB_POSE;
    }

    public Command zeroHoodCommand() {
        return shooter.getZeroingCommand();
    }

    public ShooterSimulation getSimulation() {
        return shooter.simulation;
    }

    public Supplier<Angle> getHoodAngleSupplier() {
        return shooter.getHoodAngleSupplier();
    }

    public Trigger isPassing() {
        return new Trigger(shooter::isPassing);
    }

    public Trigger isAtTargetSpeed() {
        return new Trigger(shooter::isAtTargetSpeed);
    }

    public Trigger isBackward() {
        return new Trigger(() -> shooter.getShooterMode() == ShooterMode.NO_AIM_BACKWARDS);
    }

    public void updateShooterMode(Pose2d pose) {
        boolean onScoringSide = FieldConstants.isOnScoringSide(pose);
        if (onScoringSide) {
            shooter.setShooterMode(ShooterMode.SHOOTING);
        } else {
            shooter.setShooterMode(ShooterMode.PASSING);
        }
    }
}