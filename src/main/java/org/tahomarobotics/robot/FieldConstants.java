package org.tahomarobotics.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public final class FieldConstants {
    public static final double FIELD_LENGTH_METERS = 16.54105; // 54 feet
    public static final double FIELD_WIDTH_METERS = FIELD_LENGTH_METERS / 2d;  // 27 feet

    //Blue Hub X = 4.62583
    //Red Hub X = 11.91522
    public static final Pose2d BLUE_HUB_POSE = new Pose2d(
            4.62583,
            FIELD_WIDTH_METERS / 2d,
            new Rotation2d());

    public static final Pose2d RED_HUB_POSE = new Pose2d(
            FIELD_LENGTH_METERS - BLUE_HUB_POSE.getX(),
            FIELD_WIDTH_METERS / 2d,
            new Rotation2d());
}
