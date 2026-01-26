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


import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tahomarobotics.robot.hopper.HopperIF;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.ShooterIF;
import org.tahomarobotics.robot.util.SysIDChooser;
import org.tahomarobotics.robot.vision.Vision;


public class OI {

    private static final int DRIVER_CONTROLLER_INDEX = 0;
    
    private final CommandXboxController driverController = new CommandXboxController(DRIVER_CONTROLLER_INDEX);
    private final CollectorIF collector;
    private final HopperIF hopper;
    private final Chassis chassis;
    private final Vision vision;
    private final ShooterIF shooter;
    private final IndexerIF indexer;


    public OI(RobotContainer robotContainer) {


        DriverStation.silenceJoystickConnectionWarning(Robot.isSimulation());
    collector = robotContainer.collector;
        hopper = robotContainer.hopper;
        chassis = robotContainer.chassis;
        vision = robotContainer.vision;
        shooter = robotContainer.shooter;
        indexer = robotContainer.indexer;

//        chassis.bindTeleopDrive(driverController::getLeftY, driverController::getLeftX, driverController::getRightX);

        driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));

        // toggle shooter
        driverController.a().onTrue(Commands.either(shooter.turnOn(),shooter.turnOff(),shooter.isOff()));
        //toggle indexer
        driverController.b().onTrue(Commands.either(indexer.turnOn(),indexer.turnOff(), indexer.isOff()));
        //toggle hopper
        driverController.x().onTrue(Commands.either(hopper.turnOn(),hopper.turnOff(), hopper.isOff()));

        // toggle shooter
        driverController.a().onTrue(Commands.either(shooter.turnOn(),shooter.turnOff(),shooter.isOff()));
        //toggle indexer
        driverController.b().onTrue(Commands.either(indexer.turnOn(),indexer.turnOff(), indexer.isOff()));
        //toggle hopper
        driverController.x().onTrue(Commands.either(hopper.turnOn(),hopper.turnOff(), hopper.isOff()));


        if (Robot.isSimulation()) {
            robotContainer.simulation.bindControls(driverController);
        }
    }

    public void bindSysIDButtons() {
        clearBindings();
        SysIdRoutine routine = SysIDChooser.getChosenRoutine();
        driverController.rightBumper().onTrue(Commands.runOnce(SignalLogger::start));
        driverController.leftBumper().onTrue(Commands.runOnce(SignalLogger::stop));
        driverController.povUp().whileTrue(routine.dynamic((SysIdRoutine.Direction.kForward)));
        driverController.povDown().whileTrue(routine.dynamic((SysIdRoutine.Direction.kReverse)));
        driverController.povLeft().whileTrue(routine.quasistatic((SysIdRoutine.Direction.kReverse)));
        driverController.povRight().whileTrue(routine.quasistatic((SysIdRoutine.Direction.kForward)));
    }

    public void clearBindings() {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        collector.removeDefaultCommand();
        hopper.removeDefaultCommand();
        shooter.removeDefaultCommand();
        indexer.removeDefaultCommand();
        vision.removeDefaultCommand();
        chassis.removeDefaultCommand();
        scheduler.getActiveButtonLoop().clear();
        scheduler.cancelAll();
    }
}

