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

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tahomarobotics.robot.hopper.HopperIF;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.ShooterConstants;
import org.tahomarobotics.robot.hopper.HopperIF;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.ShooterIF;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.climber.ClimberIF;
import org.tinylog.Logger;
import com.pathplanner.lib.util.FlippingUtil;

import java.util.ArrayList;
import java.util.Optional;

public class Autonomous {
    final SendableChooser<AutoPath> autoChooser = new SendableChooser<>();

    private final Chassis chassis;
    private final CollectorIF collector;
    private final ShooterIF shooter;
    private final IndexerIF indexer;
    private final HopperIF hopper;
    private final ClimberIF climber;

    private Optional<DriverStation.Alliance> previousAlliance = DriverStation.getAlliance();
    public Autonomous(RobotContainer container) {
        chassis = container.chassis;
        collector = container.collector;
        shooter = container.shooter;
        indexer = container.indexer;
        hopper = container.hopper;
        climber = container.climber;

        autoChooser.setDefaultOption("nothingburger", new AutoPath());
        autoChooser.addOption("Depot Auto", getDepotAuto());
        autoChooser.addOption("Trench Auto", getTrenchAuto());

        var selected = autoChooser.getSelected();

        if (selected == null) {
            Logger.error("Selected AutoPath was null during Autonomous initialization");
        } else if (selected.startingPoints().isEmpty()) {
            Logger.warn("Selected AutoPath had no starting position reset command.");
        } else if(!selected.startingPoints().isEmpty()) {
            Logger.info("Selected AutoPath has starting position reset command.");
        } else {
                Logger.warn("Selected AutoPath had an unexpected startingPoints state: {}", selected.startingPoints());
        }

        autoChooser.onChange((auto) ->
            {if (!RobotState.isEnabled()) autoChooser.getSelected().resetToStartingPosition(chassis);}
        );

        if (Robot.isSimulation()) {
            new Trigger(() -> {
                Optional<DriverStation.Alliance> currentAlliance = DriverStation.getAlliance();
                if (!currentAlliance.equals(previousAlliance)) {
                    previousAlliance = currentAlliance;
                    return true;
                }
                return false;
            }).onTrue(Commands.runOnce(() -> {
                autoChooser.getSelected().resetToStartingPosition(chassis);
            }).ignoringDisable(true));
        }

        SmartDashboard.putData("Auto Chooser", autoChooser);
        Logger.info("Auto Chooser published to SmartDashboard.");
    }

    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected().autoCommand();
        Logger.info("Choosing autonomous command: {}", selected);
        if (selected == null) {
            Logger.error("ERROR: CANNOT FIND AUTONOMOUS COMMAND!");
            DriverStation.reportError("ERROR: CANNOT FIND AUTONOMOUS COMMAND!", false);
            return Commands.none();
        }
        return selected;
    }

    private AutoPath getDepotAuto() {
        String name = "Depot Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        Command depotAuto =
                chassis.pathCommand("Start to Depot", startingPoints)
                .alongWith(collector.zeroCollectorCommand())
                .alongWith(shooter.zeroHoodCommand())
                .alongWith(climber.zeroClimberCommand())
                        .andThen(collector.collect())
                        .andThen(chassis.pathCommand("Plow Through Depot", startingPoints))
                        .andThen(collector.idle())
                        .andThen(chassis.pathCommand("Depot to Hub", startingPoints))
                        .andThen(shooter.aimShooter(chassis::getDistanceToTarget))
                        .andThen(Commands.waitSeconds(1.5))
                        .andThen(shooter.turnOff())
                        .andThen(chassis.pathCommand("Hub to Climb Line-Up", startingPoints)
                        ).withName(name);
                chassis.pathCommand("Start to Depot",startingPoints)
                    .andThen(chassis.pathCommand("Plow Through Depot",startingPoints))
                        .raceWith(collector.collect())
                    .andThen(chassis.pathCommand("Depot to Hub",startingPoints))
                    .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
                        .alongWith(indexer.index(chassis::getDistanceToTarget))
                        .alongWith(hopper.index())
                            .withTimeout(1.5))
                    .andThen(chassis.pathCommand("Hub to Climb Line-Up",startingPoints)
                ).withName(name);

        return new AutoPath(name, depotAuto, startingPoints);
    }

    private AutoPath getTrenchAuto() {
        String name = "Trench Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        Command trenchAuto =
        collector.stow()
                .alongWith(shooter.setHoodAngle(ShooterConstants.HOOD_ZERO_ANGLE))
                        .andThen(chassis.pathCommand("Start to Shoot", startingPoints))
                        .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
                                .alongWith(indexer.index(chassis::getDistanceToTarget))
                                .alongWith(hopper.index())
                            .raceWith(Commands.waitSeconds(0.5)))
                        .andThen(chassis.pathCommand("Shoot to Center", startingPoints))
                        .andThen(collector.collect()
                        .raceWith(chassis.pathCommand("Collect Center", startingPoints)))
                        .andThen(collector.idle())
                        .andThen(chassis.pathCommand("Center to Shoot", startingPoints))
                        .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
                                .alongWith(indexer.index(chassis::getDistanceToTarget))
                                .alongWith(hopper.index())
                            .raceWith(Commands.waitSeconds(1.5)))
                        .andThen(shooter.idle())
                        .withName(name);
        return new AutoPath(name, trenchAuto, startingPoints);
    }

    record AutoPath(String name, Command autoCommand, ArrayList<Pose2d> startingPoints) {
        //No-op
        AutoPath() {
            this ("nothingburger", Commands.none().withName("nothingburger"), new ArrayList<>());
        }

        void resetToStartingPosition(Chassis chassis) {
            if (startingPoints == null) {
                Logger.warn("AutoPath has no starting points to reset NULL", name);
                return;
            } else if (startingPoints.isEmpty()) {
                Logger.warn("AutoPath has no starting points to reset EMPTY", name);
                return;
            }

            Pose2d originalPose = startingPoints.get(0);
            boolean isRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
            Pose2d poseToSet = isRed ? FlippingUtil.flipFieldPose(originalPose) : originalPose;

            CommandScheduler.getInstance().schedule(chassis.resetRobotPose(poseToSet));
        }
    }
}
