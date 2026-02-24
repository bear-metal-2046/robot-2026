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
package org.tahomarobotics.robot.vision;

import java.util.function.Supplier;

import org.tahomarobotics.robot.util.TriConsumer;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Vision {
    final VisionSubsystem vision;

    public Vision(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer, Supplier<Rotation2d> chassisHeadingSupplier) {
        this(new VisionSubsystem(visionMeasurementConsumer, chassisHeadingSupplier));
    }

    private Vision(VisionSubsystem vision) {
        this.vision = vision;
    }

    public Command useIMUHeading() {
        return Commands.runOnce(vision::useIMUHeading).ignoringDisable(true);
    }

    public Command useVisionHeading() {
        return Commands.runOnce(vision::useVisionHeading).ignoringDisable(true);
    }

    public void removeDefaultCommand() {
        vision.removeDefaultCommand();
    }
    
    public VisionSimulation getSimulation() {
        return vision.getSimulation();
    }
}
