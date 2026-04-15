package org.tahomarobotics.robot.util;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

public class FeedForwardProfiledPIDController extends ProfiledPIDController {
    private final double kS;
    private final double kV;

    public FeedForwardProfiledPIDController(double kP, double kI, double kD, double kS, double kV, Constraints constraints) {
        super(kP, kI, kD, constraints);
        this.kS = kS;
        this.kV = kV;
    }

    @Override
    public double calculate(double setpoint, double measurement) {
        // Calculate the PID output so the profile is updated first
        double pidOutput = super.calculate(setpoint, measurement);

        // Calculate the feedforward based on the target velocity from the profile
        double targetVelocity = getGoal().velocity;
        double velSignum = Math.signum(targetVelocity);

        // In order to get target acceleration from the profile, we'd essentially have to re-implement the trapezoidal profile
        // class, so the acceleration feedforward has been omitted for now. If we find that we need it, we can add it in later.
        double feedforward = 
            kS * velSignum // Multiply kS by the sign of the velocity to get the correct direction of the static feedforward
            + kV * targetVelocity; // Multiply kV by the target velocity to get the velocity feedforward

        // Return feedback + feedforward
        return pidOutput + feedforward;
    }
}
