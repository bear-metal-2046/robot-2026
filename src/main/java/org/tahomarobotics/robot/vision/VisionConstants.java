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

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Radians;

import org.photonvision.simulation.SimCameraProperties;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;

public class VisionConstants {

    public static final CameraConfiguration ANGLED_CAMERA = new CameraConfiguration(
            "limelight-angled",
            new Transform3d(
                new Translation3d(Inches.of(-9.372), Inches.of(2.938), Inches.of(17.873)),
                new Rotation3d(Degrees.of(0), Degrees.of(-144), Degrees.of(180))
            )
    );

    public static final CameraConfiguration FLAT_CAMERA = new CameraConfiguration(
            "limelight",
            new Transform3d(
                    new Translation3d(Inches.of(-10.704), Inches.of(-2.938), Inches.of(17.355)),
                    new Rotation3d(Degrees.of(0), Degrees.of(54.0), Degrees.of(180))
            )
    );

    public static final CameraConfiguration ANGLED_BEARODACTYL_CAMERA = new CameraConfiguration(
        "limelight",
        new Transform3d(
                    new Translation3d(-0.269, 0.296, 0.488),
                    new Rotation3d(-0.015, -0.636, -3.115)
        )
    );

    public static final CameraConfiguration HINDENBEARG_CAMERA = new CameraConfiguration(
        "hindenbearg-camera",
        new Transform3d(
            new Translation3d(Inches.of(0), Inches.of(0), Inches.of(0)),
            new Rotation3d(Degrees.of(0), Degrees.of(0), Degrees.of(0))
        )
    );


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

    public static final Vector<N3> MEGATAG1_STANDARD_DEVIATIONS = VecBuilder.fill(99999, 99999, 0);
    public static final Vector<N3> MEGATAG2_STANDARD_DEVIATIONS = VecBuilder.fill(0.15,0.15, 0);
    public static final Vector<N3> RECONVERGE_MEGATAG1_HEADING_STANDARD_DEVIATIONS = VecBuilder.fill(0.5, 0.5, 5); // Used while robot is disabled or chassis is stopped
    public static final Vector<N3> ENABLED_STANDARD_DEVIATIONS = VecBuilder.fill(0.5, 0.5, 99999);

    public static final AprilTagFieldLayout APRIL_TAG_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    // lower for simulation cpu performance
    private static final int HORIZONTAL_RESOLUTION = 640;
    private static final int VERTICAL_RESOLUTION = 400;

    public static final Angle HORIZONTAL_FOV = Degrees.of(82.0);
    public static final Angle VERTICAL_FOV = Degrees.of(56.2);
    public static final Angle DIAGONAL_FOV = Radians.of(
        2d * Math.atan(Math.hypot(Math.tan(HORIZONTAL_FOV.in(Radians) / 2d), Math.tan(VERTICAL_FOV.in(Radians) / 2d)))
    );

    public static final SimCameraProperties LL4_1280_800 = new SimCameraProperties()
        .setCalibration(HORIZONTAL_RESOLUTION, VERTICAL_RESOLUTION, 
            Rotation2d.fromRadians(DIAGONAL_FOV.in(Radians)));

    public static enum IMUMode {
        EXTERNAL_ONLY(0),
        EXTERNAL_SEED(1),
        INTERNAL_ONLY(2),
        INTERNAL_MT1_ASSIST(3),
        INTERNAL_EXTERNAL_ASSIST(4);

        final int mode;

        IMUMode(int mode) {
            this.mode = mode;
        }
    }
}
