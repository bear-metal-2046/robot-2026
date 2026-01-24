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
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.collector.Collector;
import org.tahomarobotics.robot.hopper.Hopper;
import org.tahomarobotics.robot.indexer.Indexer;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.Identity.RobotIdentity;
import org.tahomarobotics.robot.vision.Vision;

import com.ctre.phoenix6.SignalLogger;

import org.tahomarobotics.robot.shooter.Shooter;

public class OI {

    private static final int DRIVER_CONTROLLER_INDEX = 0;

    private final CommandXboxController driverController = new CommandXboxController(DRIVER_CONTROLLER_INDEX);
    private final Collector collector;
    private final Hopper hopper;
    private final Chassis chassis;
    private final Vision vision;
    private final Shooter shooter;
    private final Indexer indexer;


    public OI(RobotContainer robotContainer) {

        DriverStation.silenceJoystickConnectionWarning(Robot.isSimulation());
        hopper = robotContainer.hopper;
        collector = robotContainer.collector;
        chassis = robotContainer.chassis;
        vision = robotContainer.vision;
        shooter = robotContainer.shooter;
        indexer = robotContainer.indexer;

        chassis.bindTeleopDrive(driverController::getLeftY, driverController::getLeftX, driverController::getRightX);

        SmartDashboard.putData("Seed Vision Heading", vision.useVisionHeading());
        SmartDashboard.putData("Stop Seeding Vision Heading", vision.useIMUHeading());
        driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));

        if (Identity.getIdentity() == RobotIdentity.CAMERA_BOT) {
            org.tinylog.Logger.info("Not binding hopper, shooter, or indexer commands because identity is " + Identity.getIdentity());
        } else {
            // toggle shooter
            driverController.a().onTrue(Commands.either(shooter.turnOn(),shooter.turnOff(),shooter.isOff()));
            //toggle indexer
            driverController.b().onTrue(Commands.either(indexer.turnOn(),indexer.turnOff(), indexer.isOff()));
            //toggle hopper
            driverController.x().onTrue(Commands.either(hopper.turnOn(),hopper.turnOff(), hopper.isOff()));
        }

        driverController.back().onTrue(Commands.runOnce(() -> robotContainer.simulation.resetFieldForAuto()));
    }

    public void initSysId() {
        driverController.rightBumper().onTrue(Commands.runOnce(() -> SignalLogger.start()).ignoringDisable(true));
        driverController.leftBumper().onTrue(Commands.runOnce(() -> SignalLogger.stop()).ignoringDisable(true));

        driverController.povLeft().whileTrue(shooter.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        driverController.povRight().whileTrue(shooter.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        driverController.povUp().whileTrue(shooter.sysIdDynamic(SysIdRoutine.Direction.kReverse));
        driverController.povDown().whileTrue(shooter.sysIdDynamic(SysIdRoutine.Direction.kForward));
    }
}
