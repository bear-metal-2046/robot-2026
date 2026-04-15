package org.tahomarobotics.robot.util;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

public class FeedForwardProfiledPIDController extends ProfiledPIDController {

    private final double kS;
    private final double kV;
    private final double kA;
    private final Constraints constraints;

    FeedForwardProfiledPIDController(double kP, double kI, double kD, double kS, double kV, double kA, Constraints constraints) {
        super(kP, kI, kD, constraints);
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.constraints = constraints;
    }

    @Override
    public double calculate(double setpoint, double measurement) {
        double targetVelocity = getGoal().velocity;
        double velSignum = Math.signum(targetVelocity);

        double feedforward = 
            kS * velSignum
            + kV * targetVelocity 
            + kA * (Math.abs(targetVelocity) < Math.abs(constraints.maxVelocity) ? constraints.maxAcceleration * velSignum : 0);
        return super.calculate(setpoint, measurement) + feedforward;
    }
}
