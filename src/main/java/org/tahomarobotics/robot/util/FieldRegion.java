package org.tahomarobotics.robot.util;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * Represents a rectangular region (bounding box) on the field.
 */
public class FieldRegion {
    public final double minX;
    private final double minY;
    private final double maxX;
    private final double maxY;

    /**
     * Creates a rectangular region.
     * @param minX Minimum X coordinate
     * @param minY Minimum Y coordinate
     * @param maxX Maximum X coordinate
     * @param maxY Maximum Y coordinate
     */
    public FieldRegion(double minX, double minY, double maxX, double maxY) {
        this.minX = minX;
        this.minY = minY;
        this.maxX = maxX;
        this.maxY = maxY;
    }

    /**
     * Checks if a point is inside the region.
     * @param x X coordinate
     * @param y Y coordinate
     * @return true if inside, false otherwise
     */
    public boolean contains(double x, double y) {
        return x >= minX && x <= maxX && y >= minY && y <= maxY;
    }

    /**
     * Checks if a pose is inside the region.
     * @param pose Pose2d object
     * @return true if inside, false otherwise
     */
    public boolean contains(Pose2d pose) {
        return contains(pose.getX(), pose.getY());
    }

    public double minX() {
    return this.minX;
    }

    public double minY() {
        return this.minY;
    }

    public double maxX() {
        return this.maxX;
    }

    public double maxY() {
        return this.maxY;
    }

    public FieldRegion expandRegion(double value) {
    return new FieldRegion(
            this.minX - value,
            this.minY - value,
            this.maxX + value,
            this.maxY + value
    );
    }
}

