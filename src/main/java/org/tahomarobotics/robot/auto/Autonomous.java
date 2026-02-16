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
package org.tahomarobotics.robot.auto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tinylog.Logger;

public class Autonomous {

    final SendableChooser<Command> autoChooser = new SendableChooser<>();

    private final Chassis chassis;
    private final CollectorIF collector;

    public Autonomous(RobotContainer container) {
        chassis = container.chassis;
        collector = container.collector;

        Command depotAuto;
            depotAuto =
                    chassis.pathCommand("Start to Depot")
                    .andThen(chassis.pathCommand("Plow Through Depot"))
                            .raceWith(collector.collectUntilCanceled())
                    .andThen(chassis.pathCommand("Depot to Hub"))
                    .andThen(container.shooter.aimShooterUntilCanceled(chassis::getDistanceToTarget)
                            .withTimeout(1.5)
                            .alongWith(container.indexer.turnOn())
                            .alongWith(container.hopper.index()))
                    .andThen(container.indexer.turnOff().alongWith(container.hopper.idle()))
                    .andThen(chassis.pathCommand("Hub to Climb Line-Up")
                    );
        autoChooser.addOption("Depot Auto", depotAuto);
        SmartDashboard.putData("Auto Chooser", autoChooser);
        Logger.info("Auto Chooser published to SmartDashboard.");
    }

    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected();
        Logger.info("Choosing autonomous command: {}", selected);
        if (selected == null) {
            Logger.error("ERROR: CANNOT FIND AUTONOMOUS COMMAND!");
            DriverStation.reportError("ERROR: CANNOT FIND AUTONOMOUS COMMAND!", false);
            return Commands.none();
        }
        return selected;
    }


}
