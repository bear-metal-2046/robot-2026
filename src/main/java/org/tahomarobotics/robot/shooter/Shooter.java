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

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
    }

    public Command turnOff() {
        return shooter.runOnce(shooter::stopShooterWheel).withName("Turn Off Shooter");
    }

    /**
     * A command that will prepare the shooter to fire when the indexer and hopper feed balls into it
     * @return A command that will aim and spin the shooter until some outside code disables it
     */

    public Command aimShooter(Supplier<Pose2d> poseSupplier) {
        return shooter.run(() -> {
                    Pose2d pose = poseSupplier.get();
                    boolean isOnScoringSide = isOnScoringSide(pose);

                    Distance distance;
                    ShooterConstants.ShooterSolution solution;

                    distance = getDistanceToHub(pose);

                    if (shooter.getShooterMode() == ShooterMode.BACKWARDS) {
                        solution = new ShooterConstants.ShooterSolution(
                            ShooterConstants.getShooterSolution(distance).velocity(),
                            ShooterConstants.HOOD_BACKWARDS_ANGLE
                        );
                        shooter.setShooterModeInternal(ShooterMode.BACKWARDS);
                    } else if (isOnScoringSide) {
                        solution = ShooterConstants.getShooterSolution(distance);
                        shooter.setShooterModeInternal(ShooterSubsystem.ShooterMode.SHOOTING);
                    } else {
                        solution = new ShooterConstants.ShooterSolution(
                                ShooterConstants.PASSING_SHOOTER_VELOCITY,
                                ShooterConstants.PASSING_HOOD_ANGLE);
                        shooter.setShooterModeInternal(ShooterSubsystem.ShooterMode.PASSING);
                    }

            Angle targetHoodAngle = solution.hoodAngle();
            AngularVelocity targetVelocity = solution.velocity();

            shooter.setHoodAngle(targetHoodAngle);
            shooter.setAngularVelocity(targetVelocity);

            Logger.recordOutput("Shooter/AimingDistanceFeet", distance.in(Feet));
            Logger.recordOutput("Shooter/TargetHoodAngle", targetHoodAngle);
            Logger.recordOutput("Shooter/TargetVelocityRPS", targetVelocity);
        }) .finallyDo(() -> {
            shooter.stopShooterWheel();
            shooter.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE);
        })
        .withName("Aim Shooter");
    }

    public Command shootBackwards(Supplier<Pose2d> poseSupplier) {
        return Commands.startRun(
            () -> shooter.setShooterMode(ShooterMode.BACKWARDS),
            () -> aimShooter(() -> Pose2d.kZero)
                .finallyDo(() -> {
                    Pose2d pose = poseSupplier.get();
                    boolean isOnScoringSide = isOnScoringSide(pose);
                    if (isOnScoringSide) {
                        shooter.setShooterModeInternal(ShooterMode.SHOOTING);
                    } else {
                        shooter.setShooterModeInternal(ShooterMode.PASSING);
                    }
                })
            .withName("Shoot Backwards")
        );
    }

    boolean isOnScoringSide(Pose2d pose) {
        boolean isRedAlliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
                == DriverStation.Alliance.Red;
        double poseX = pose.getX();

        if (isRedAlliance) {
            return poseX > ShooterConstants.RED_SHOOTING_LINE_X;
        } else {
            return poseX < ShooterConstants.BLUE_SHOOTING_LINE_X;
        }
    }

    public BooleanSupplier scoringSideSupplier(Pose2d pose) {
        return () -> isOnScoringSide(pose);
    }

    private Distance getDistanceToHub(Pose2d pose) {
        Pose2d hubPose = getTargetHubPose();
        double distance = pose.getTranslation().getDistance(hubPose.getTranslation());
        return Meters.of(distance);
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

    @Override
    public Supplier<Angle> getHoodAngleSupplier() {
        return shooter.getHoodAngleSupplier();
    }

    public void setupProtectedTrigger(Trigger protectedTrigger, Supplier<Pose2d> poseSupplier) {
        shooter.setupProtectedTrigger(protectedTrigger, poseSupplier);
    }

    /** Returns true if shooter is in protected mode (hood locked, shooting disabled) */
    public boolean isProtected() {
        return shooter.getShooterMode() == ShooterMode.PROTECTED;
    }

    public boolean isBackward() {
        return shooter.getShooterMode() == ShooterMode.BACKWARDS;
    }
}