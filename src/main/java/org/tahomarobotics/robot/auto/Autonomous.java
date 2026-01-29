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

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import org.json.simple.parser.ParseException;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tinylog.Logger;

import java.io.IOException;

public class Autonomous {

    final SendableChooser<Command> autoChooser = new SendableChooser<>();

    private final Chassis chassis;

    public Autonomous(RobotContainer container) {

        chassis = container.chassis;
        AutoBuilder.resetOdom(Robot.STARTING_ROBOT_POSE);
        Command depotAuto;
        try {
            depotAuto =
                    AutoBuilder.followPath(PathPlannerPath.fromPathFile("Start to Depot"))
                    .andThen(container.collector.collect())
                    .andThen(AutoBuilder.followPath(PathPlannerPath.fromPathFile("Plow Through Depot"))
                    .andThen(container.collector.idle())
                    .andThen(AutoBuilder.followPath(PathPlannerPath.fromPathFile("Depot to Hub"))
                    .andThen(container.shooter.turnOn())
                    //Not quite sure how to tell if the hopper is empty? Time?
                    .andThen(Commands.waitSeconds(1.5))
                    .andThen(container.shooter.turnOff())
                    .andThen(AutoBuilder.followPath(PathPlannerPath.fromPathFile("Hub to Climb Line-Up")
                    ))));
        } catch (Exception e) {
            e.printStackTrace();
            throw new RuntimeException();
        }
        autoChooser.addOption("Depot Auto", depotAuto);
        SmartDashboard.putData("Auto Chooser", autoChooser);
        Logger.info("Autochooser published to SmartDashboard.");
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
