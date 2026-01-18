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

package org.tahomarobotics.robot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.indexer.Indexer;
import org.tahomarobotics.robot.shooter.Shooter;

import com.ctre.phoenix6.SignalLogger;

public class OI {
    
    private static final int DRIVER_CONTROLLER_INDEX = 0;
    
    private final CommandXboxController driverController = new CommandXboxController(DRIVER_CONTROLLER_INDEX);
    private final Chassis chassis;
    private final Indexer indexer;
    private final Shooter shooter;

    public OI(RobotContainer robotContainer) {
    
        //DriverStation.silenceJoystickConnectionWarning(Robot.isSimulation());
        this.chassis = robotContainer.chassis;
        this.indexer = robotContainer.indexer;
        this.shooter = robotContainer.shooter;

        // Drive LS - Translation, Drive RS X Axis - Rotation
        chassis.bindTeleopDrive(driverController::getLeftY, driverController::getLeftX, driverController::getRightX);

        // Drive Start - Begin Swerve Align TODO: Change before comp
        // Drive Back - Finish Swerve Align TODO: Change before comp
        driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));

        // Drive A - Toggle Shooter
        driverController.a().onTrue(Commands.either(shooter.turnOn(),shooter.turnOff(),shooter.isOff()));

        // Drive B - Toggle Indexer
        driverController.b().onTrue(Commands.either(indexer.turnOn(),indexer.turnOff(),indexer.isOff()));

        
    }

    public Command signalLoggerStart() {
        return Commands.runOnce(SignalLogger::start);
    }

    public Command signalLoggerStop() {
        return Commands.runOnce(SignalLogger::stop);
    }

    /*
     * Called in Robot::testInit, this binds controller inputs to SysID routines
     */
    public void initSysId() {
        // Drive Y - Start Phoenix Signal Logger
        driverController.y().onTrue(signalLoggerStart());

        // Drive X: Stop Phoenix Signal Logger
        driverController.x().onTrue(signalLoggerStop());

        // Drive D-Pad - SysID routines
        driverController.povRight().whileTrue(shooter.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        driverController.povLeft().whileTrue(shooter.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        driverController.povUp().whileTrue(shooter.sysIdDynamic(SysIdRoutine.Direction.kForward));
        driverController.povDown().whileTrue(shooter.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    }
}
