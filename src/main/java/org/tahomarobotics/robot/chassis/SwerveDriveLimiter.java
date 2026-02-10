package org.tahomarobotics.robot.chassis;

import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.AngularAcceleration;

public class SwerveDriveLimiter {


    private SwerveModuleState[] prevStates;
    private double prevTime;
    private SwerveDriveKinematics kinematics;

    private double accelerationLimit = null; //whatever the acceleration limit is

    public SwerveDriveLimiter(ChassisSpeeds speeds) {
        kinematics = new SwerveDriveKinematics(); //add module offsets from the center of the robot
        prevStates = kinematics.toSwerveModuleStates(speeds);
        prevTime = MathSharedStore.getTimestamp();
    }

    public ChassisSpeeds calculate(ChassisSpeeds speeds) {
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
        double[] acceleration = new double[states.length];
        SwerveModuleState[] limited = new SwerveModuleState[4];
        System.arraycopy(states, 0, limited, 0, states.length);

        double currentTime = MathSharedStore.getTimestamp();
        double dT = currentTime - prevTime;
        prevTime = currentTime;

        double averageAcceleration = 0;
        boolean brakeMode = true;
        for (int i = 0; i < states.length; i++) {
            brakeMode &= states[i].speedMetersPerSecond == 0.0;
            acceleration[i] = (states[i].speedMetersPerSecond - prevStates[i].speedMetersPerSecond) / dT;
            averageAcceleration += Math.abs(acceleration[i]);
        }
        averageAcceleration /= states.length;

        double scale = averageAcceleration > accelerationLimit ? accelerationLimit / averageAcceleration : 1.0;

        for (int i = 0; i < states.length; i++) {
            limited[i].speedMetersPerSecond = brakeMode ? 0.0 : prevStates[i].speedMetersPerSecond + scale * acceleration[i] * dT;
        }

        prevStates = limited;
        return kinematics.toChassisSpeeds(limited);
    }
}