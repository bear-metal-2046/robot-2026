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

import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.LinearAcceleration;

public class SwerveDriveLimiter {

    private final SwerveDriveKinematics kinematics;
    private SwerveModuleState[] prevStates;
    private double prevTime;

    private final double accelerationLimit = 6; //in meters per second squared
    //can be changed (6-10 is a good range) when more acceleration is desired, not some magical value

    public SwerveDriveLimiter(ChassisSpeeds speeds) {
        kinematics = new SwerveDriveKinematics(ChassisConstants.PP_RobotConfig.moduleLocations);
        prevStates = kinematics.toSwerveModuleStates(speeds);
        prevTime = MathSharedStore.getTimestamp();
        //the prevStates and prevTime will get refreshed when calculate is called
    }

    public void informCalculatorAboutMotorsBraking() {
        for(SwerveModuleState prevState : prevStates)
            prevState.speedMetersPerSecond = 0;
        prevTime = MathSharedStore.getTimestamp();
    }

    public SwerveDriveLimiter(SwerveDriveKinematics kinematics, LinearAcceleration maxAcceleration) {
        this.kinematics = kinematics;
        this.accelerationLimit = maxAcceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond);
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

        double currentTime = MathSharedStore.getTimestamp();
        //get the current time
        double dT = currentTime - prevTime;
        //get the change in time since prevTime
        prevTime = currentTime;
        //set the "previous" time to now, ostensibly for use the next time calculate() calls

        double averageAcceleration = 0;
        //create a double at zero
        boolean brakeMode = true;
        //start with BreakMode true
        for (int i = 0; i < states.length; i++) {
            //for every swerve module:
            brakeMode &= states[i].speedMetersPerSecond == 0.0;
            //if the requested speed for this swerve isn't 0, set brakeMode to false
            acceleration[i] = (states[i].speedMetersPerSecond - prevStates[i].speedMetersPerSecond) / dT;
            //set the double in our empty acceleration list to
            //(difference in this module's speed since last measured) / (difference in time), aka the derivative
            averageAcceleration += Math.abs(acceleration[i]);
            //add that calculated difference to this double (it started at zero)
        }
        averageAcceleration /= states.length;
        //divide the total Acceleration by how many modules were contributing to it (take the average)

        boolean requiresLimiting = averageAcceleration > accelerationLimit;
        // returns true if the requested acceleration is larger than the limit, otherwise false
        double scale = requiresLimiting ? accelerationLimit / averageAcceleration : 1.0;
        //set scale to 1 if the requested acceleration is fine,
        //but if it's not, set scale to the max/avg, which will be less than 1

        for (int i = 0; i < states.length; i++) {
            //for every swerve module:
            limited[i].speedMetersPerSecond = brakeMode ? 0.0 : prevStates[i].speedMetersPerSecond + scale * acceleration[i] * dT;
            //if the robot is in brake mode, set the speed of this module to zero
            //otherwise, set it to what the previous speed was plus the change in speed (scaled)
        }
        prevStates = limited;
        //set the "previous" states to what they are now
        return kinematics.toChassisSpeeds(limited);
        //return the calculated SwerveModuleStates as a single ChassisSpeeds instead.
    }

    public void reset(ChassisSpeeds chassisSpeeds) {
        prevStates = kinematics.toSwerveModuleStates(chassisSpeeds);
        prevTime = MathSharedStore.getTimestamp();
    }
}