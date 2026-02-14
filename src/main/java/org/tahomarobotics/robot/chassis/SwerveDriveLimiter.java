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
package org.tahomarobotics.robot.chassis;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.wpilibj.RobotController;
import org.littletonrobotics.junction.Logger;


public class SwerveDriveLimiter {

    private final SwerveDriveKinematics kinematics;
    private SwerveModuleState[] prevStates;
    private double prevTime;
    private static final double MICROSECONDS_TO_SECONDS = 0.000001;

    private final double accelerationLimit; //in meters per second squared
    private final double decelerationLimit; //in meters per second squared

    public SwerveDriveLimiter(SwerveDriveKinematics kinematics, LinearAcceleration maxAcceleration, LinearAcceleration maxDeceleration) {
        this.kinematics = kinematics;
        this.accelerationLimit = maxAcceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond);
        this.decelerationLimit = -maxDeceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond);
        prevTime = RobotController.getFPGATime() * MICROSECONDS_TO_SECONDS;
        prevStates = new SwerveModuleState[4];
        //the prevStates and prevTime will get refreshed when calculate or reset is called
    }

    public ChassisSpeeds calculate(ChassisSpeeds speeds) {
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
        //convert ChassisSpeeds into individual speeds and rotations per swerve module (SwerveModuleStates)
        double[] acceleration = new double[states.length];
        //create a new empty list of doubles, probably 4 items long (for 4 swerve modules)
        SwerveModuleState[] limited = new SwerveModuleState[4];
        //create a new empty list of SwerveModuleStates
        System.arraycopy(states, 0, limited, 0, states.length);
        //make "limited" match "states" exactly

        double currentTime = RobotController.getFPGATime() * MICROSECONDS_TO_SECONDS;
        //get the current time
        double dT = currentTime - prevTime;
        //get the change in time since prevTime
        prevTime = currentTime;
        //set the "previous" time to now, ostensibly for use the next time calculate() calls

        double averageAcceleration = 0;
        //create a double at zero
        for (int i = 0; i < states.length; i++) {
            //for every swerve module:
            acceleration[i] = Math.signum(states[i].speedMetersPerSecond) *
                    (states[i].speedMetersPerSecond - prevStates[i].speedMetersPerSecond) / dT;
            //set the double in our empty acceleration list to
            //(difference in this module's speed since last measured) / (difference in time), aka the derivative
            //The value will be positive for acceleration, negative for deceleration, positive for a mix of both
            averageAcceleration += acceleration[i];
            //add that calculated difference to this double, and if the change is negative while
            //the speeds are negative, treats it as acceleration as opposed to deceleration
        }
        averageAcceleration /= states.length;
        //divide the total Acceleration by how many modules were contributing to it (take the average)

        boolean requiresLimiting = !((decelerationLimit < averageAcceleration) && (averageAcceleration < accelerationLimit));
        // returns false if averageAcceleration is within the range between
        // the deceleration lower bound and the acceleration higher bound. Otherwise true.
        double scale = requiresLimiting ? accelerationLimit / averageAcceleration : 1.0;
        //set scale to 1 if the requested acceleration is fine,
        //but if it's not, set scale to the max/avg, which will be less than 1

        for (int i = 0; i < states.length; i++) {
            //for every swerve module:
            limited[i].speedMetersPerSecond = prevStates[i].speedMetersPerSecond + scale * acceleration[i] * dT;
            //set the speed of this module to what the previous speed was plus the change in speed (scaled)
        }


        prevStates = limited;
        SwerveDriveKinematics.desaturateWheelSpeeds(prevStates,ChassisConstants.MAX_LINEAR_VELOCITY);
        //Set the "previous" states to what they are now. Those states will get desaturated by default in
        //ChassisSubsystem, so that detail is added to prevStates to ensure accuracy
        return kinematics.toChassisSpeeds(limited);
        //return the calculated SwerveModuleStates as a single ChassisSpeeds instead.
    }

    public void reset(ChassisSpeeds chassisSpeeds) {
        prevStates = kinematics.toSwerveModuleStates(chassisSpeeds);
        prevTime = RobotController.getFPGATime() * MICROSECONDS_TO_SECONDS;
    }
}