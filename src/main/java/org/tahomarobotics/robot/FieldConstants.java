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
package org.tahomarobotics.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Meters;

import org.tahomarobotics.robot.vision.VisionConstants;

import com.pathplanner.lib.util.FlippingUtil;

public final class FieldConstants {
    public static final Distance FIELD_LENGTH = Meters.of(VisionConstants.APRIL_TAG_LAYOUT.getFieldLength()); // 54 feet
    public static final Distance FIELD_WIDTH = Meters.of(VisionConstants.APRIL_TAG_LAYOUT.getFieldWidth());  // 27 feet

    public static final Pose2d BLUE_HUB_POSE = new Pose2d(
            4.62583,
            FIELD_WIDTH.in(Meters) / 2d,
            new Rotation2d());

    public static final Pose2d RED_HUB_POSE = FlippingUtil.flipFieldPose(BLUE_HUB_POSE);

    public static final Pose2d BLUE_DEPOT_PASSING_POSE = new Pose2d(
            0.5,
            7,
            new Rotation2d());

    public static final Pose2d BLUE_OUTPOST_PASSING_POSE = new Pose2d(
            0.5,
            1.5,
            new Rotation2d());

    public static final Pose2d RED_DEPOT_PASSING_POSE =
            FlippingUtil.flipFieldPose(BLUE_OUTPOST_PASSING_POSE);

    public static final Pose2d RED_OUTPOST_PASSING_POSE =
            FlippingUtil.flipFieldPose(BLUE_DEPOT_PASSING_POSE);

    public static final double WIDTH_CENTER_LINE = FIELD_WIDTH.in(Meters) / 2d;

    public static final double BLUE_WALL_LINE = 0.0;
    public static final double RED_WALL_LINE = 16.5;
}
