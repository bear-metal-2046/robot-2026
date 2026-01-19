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

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;

import static edu.wpi.first.units.Units.Inches;
import java.io.IOException;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import static edu.wpi.first.units.Units.Degrees;

public class VisionConstants {

    public static CameraConfiguration TEST_CAMERA;

    // Default offsets
    static {
        TEST_CAMERA = new CameraConfiguration(
                "limelight",
                new Transform3d(
                        new Translation3d(Inches.of(4.5), Inches.of(0), Inches.of(8.66142)),
                        new Rotation3d(Degrees.of(0), Degrees.of(0), Degrees.of(0))
                        )
                );
    }


    public record CameraConfiguration(String name, Transform3d offset){
        public double[] getTransformArray() {
            return new double[] {
                    offset.getTranslation().getMeasureX().in(Units.Meters),
                    offset.getTranslation().getMeasureY().in(Units.Meters),
                    offset.getTranslation().getMeasureZ().in(Units.Meters),
                    offset.getRotation().getMeasureX().in(Units.Degree),
                    offset.getRotation().getMeasureY().in(Units.Degree),
                    offset.getRotation().getMeasureZ().in(Units.Degree)
            };
        }

    }

    public static final Vector<N3> MEGATAG1_STANDARD_DEVIATIONS = VecBuilder.fill(99999,99999, 0);
    public static final Vector<N3> MEGATAG2_STANDARD_DEVIATIONS = VecBuilder.fill(0.15,0.15, 0);

    // TODO: replace with actual layout for 2026 Rebuilt from Wpilib
    public static final String kResourcePath = "/apriltags/2026-rebuilt.json";
    
    public static AprilTagFieldLayout loadLayout() {
        try {
            // This loads from inside the internal JAR resource
            return AprilTagFieldLayout.loadFromResource(kResourcePath);
        } catch (IOException e) {
            System.err.println("Could not load AprilTag layout: " + e.getMessage());
            return null;
        }
    }

    public static AprilTagFieldLayout APRIL_TAG_LAYOUT = loadLayout();
}
