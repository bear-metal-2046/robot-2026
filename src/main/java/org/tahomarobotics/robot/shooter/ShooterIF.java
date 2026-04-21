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

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface ShooterIF {

    default void setDefaultCommand(Command defaultCommand) {
        // No-op stub.
    }

    default BooleanSupplier scoringSideTrigger(Pose2d pose)
    {
        return () -> false;
    }

    default Command turnOff() {
        return Commands.none();
    }

    default Command idle() {
        return Commands.none();
    }

    default Command aimShooter(Supplier<Pose2d> predictedPoseSupplier, Supplier<Pose2d> poseSupplier) {
        return Commands.none();
    }

    default Command spinupShooter(Supplier<Pose2d> poseSupplier) {
        return Commands.none();
    }

    default Trigger isBackward() {
        return new Trigger(() -> false);
    }

    default Command shootBackwardsNoAim(Supplier<Pose2d> poseSupplier) {
        return Commands.none();
    }

    default Command shootBackwardsWithAim(Supplier<Pose2d> poseSupplier) {
        return Commands.none();
    }

    default Command increaseFudgeCommand(){return Commands.none();}

    default Command decreaseFudgeCommand(){return Commands.none();}

    default Command zeroHoodCommand() {
        return Commands.none();
    }

    default ShooterSimulation getSimulation() {
        return null;
    }

    default Supplier<Angle> getHoodAngleSupplier() {
        return () -> Degrees.zero();
    }

    default Trigger isPassing() {
        return new Trigger(() -> false);
    }

    default Trigger isAtTargetSpeed() {
        return new Trigger(() -> false);
    }
}
