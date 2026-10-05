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

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class SwerveDriveLimiter {
  private final SlewRateLimiter xLimiter;
  private final SlewRateLimiter yLimiter;
  private final SlewRateLimiter omegaLimiter;

  public SwerveDriveLimiter(double maxLinearAccelMps2, double maxAngularAccelRadPs2) {
    this.xLimiter = new SlewRateLimiter(maxLinearAccelMps2);
    this.yLimiter = new SlewRateLimiter(maxLinearAccelMps2);
    this.omegaLimiter = new SlewRateLimiter(maxAngularAccelRadPs2);
  }

  public ChassisSpeeds calculate(ChassisSpeeds inputSpeeds) {
    return new ChassisSpeeds(
        xLimiter.calculate(inputSpeeds.vxMetersPerSecond),
        yLimiter.calculate(inputSpeeds.vyMetersPerSecond),
        omegaLimiter.calculate(inputSpeeds.omegaRadiansPerSecond));
  }

  public void reset(ChassisSpeeds currentSpeeds) {
    xLimiter.reset(currentSpeeds.vxMetersPerSecond);
    yLimiter.reset(currentSpeeds.vyMetersPerSecond);
    omegaLimiter.reset(currentSpeeds.omegaRadiansPerSecond);
  }
}
