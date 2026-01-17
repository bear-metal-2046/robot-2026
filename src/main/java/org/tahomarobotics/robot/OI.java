/*
 * MIT License
 *
 * Copyright (c) 2025 Bear Metal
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
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.collector.Collector;
import org.tahomarobotics.robot.indexer.Indexer;

public class OI {
    
    private static final int DRIVER_CONTROLLER_INDEX = 0;
    
    private final CommandXboxController driverController = new CommandXboxController(DRIVER_CONTROLLER_INDEX);
    private final Chassis chassis;
    private final Collector collector;
    private final Indexer indexer;

    public OI(RobotContainer robotContainer) {
    
        //DriverStation.silenceJoystickConnectionWarning(Robot.isSimulation());
        chassis = robotContainer.chassis;
        collector = robotContainer.collector;
        indexer = robotContainer.indexer;
        chassis.bindTeleopDrive(driverController::getLeftY, driverController::getLeftX, driverController::getRightX);

        indexer.setDefaultCommand(indexer.dynamicPercentageControl(driverController::getLeftTriggerAxis));
        collector.setDefaultCommand(collector.dynamicPercentageControl(driverController::getRightTriggerAxis));

        driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));
    }
}
