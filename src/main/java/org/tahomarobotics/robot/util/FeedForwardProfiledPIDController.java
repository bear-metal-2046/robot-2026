package org.tahomarobotics.robot.util;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

public class FeedForwardProfiledPIDController extends ProfiledPIDController {

    private final FeedForwardConstants feedforwardConstants;
    private final Constraints constraints;

    FeedForwardProfiledPIDController(double kP, double kI, double kD, FeedForwardConstants feedforwardConstants, Constraints constraints) {
        super(kP, kI, kD, constraints);
        this.feedforwardConstants = feedforwardConstants;
        this.constraints = constraints;
    }

    @Override
    public double calculate(double setpoint, double measurement) {
        double targetVelocity = getGoal().velocity;
        double velSignum = Math.signum(targetVelocity);

        double feedforward = 
            feedforwardConstants.kS * velSignum
            + feedforwardConstants.kV * targetVelocity 
            + feedforwardConstants.kA * (Math.abs(targetVelocity) < Math.abs(constraints.maxVelocity) ? constraints.maxAcceleration * velSignum : 0);
        return super.calculate(setpoint, measurement) + feedforward;
    }

    record FeedForwardConstants(double kS, double kV, double kA) {}
}
