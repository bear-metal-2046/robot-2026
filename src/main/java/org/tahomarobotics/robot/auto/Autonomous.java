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
    private final ClimberIF climber;

    private Optional<DriverStation.Alliance> previousAlliance = DriverStation.getAlliance();
    public Autonomous(RobotContainer container) {
        chassis = container.chassis;
        collector = container.collector;
        shooter = container.shooter;
        indexer = container.indexer;
        climber = container.climber;

        autoChooser.setDefaultOption("nothingburger", new AutoPath());
        // autoChooser.addOption("Move to shooting pos auto", getShootingPositionAuto(true));
        autoChooser.addOption("Half Field Our Side Collect Auto (Depot Side)", getHalfFieldOurSideCollectAuto(true));
        autoChooser.addOption("Half Field Our Side Collect Auto (Outpost Side)", getHalfFieldOurSideCollectAuto(false));
         autoChooser.addOption("Half Field Center Line Collect Auto (Outpost Side)", getHalfFieldCenterLineCollectAuto(false));
         autoChooser.addOption("Half Field Center Line Collect Auto (Depot Side)", getHalfFieldCenterLineCollectAuto(true));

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
            {if (!RobotState.isEnabled()) {
                autoChooser.getSelected().resetToStartingPosition(chassis);
                logSelectedPath(autoChooser.getSelected());
            }}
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
                var s = autoChooser.getSelected();
                if (s != null) {
                    s.resetToStartingPosition(chassis);
                }
            }).ignoringDisable(true));
        }

        SmartDashboard.putData("Auto Chooser", autoChooser);
        Logger.info("Auto Chooser published to SmartDashboard.");
        logSelectedPath(autoChooser.getSelected());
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

    private void logSelectedPath(AutoPath auto) {
        if (auto == null) {
            return;
        }

        boolean isRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;

        Pose2d[] poses = auto.pathPoses().stream()
            .map(p -> isRed ? FlippingUtil.flipFieldPose(p) : p)
            .toArray(Pose2d[]::new);
        org.littletonrobotics.junction.Logger.recordOutput("Auto/SelectedPath", poses);
    }

    //not a strategic auto :( Works, though.
//    private AutoPath getDepotAuto() {
//        String name = "Depot Auto";
//        ArrayList<Pose2d> startingPoints = new ArrayList<>();
//        ArrayList<Pose2d> pathPoses = new ArrayList<>();
//
//        Command depotAuto =
//                chassis.pathCommand("Start to Depot", startingPoints, pathPoses)
//                        .alongWith(collector.zeroCollectorCommand())
//                        .alongWith(shooter.zeroHoodCommand())
//                        .alongWith(climber.zeroClimberCommand())
//                        //will zero regardless of if the robot has already zeroed, because
//                        //we want to test how an auto will work in a match and auto will be called
//                        //first and only once, so it isn't a problem for actual matches
//                    .andThen(collector.deploy())
//                    .andThen(chassis.pathCommand("Plow Through Depot", startingPoints, pathPoses)
//                        .raceWith(collector.collect()))
//                    .andThen(collector.stow())
//                    .andThen(chassis.pathCommand("Depot to Hub", startingPoints, pathPoses))
//                        .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
//                                .alongWith(indexer.index(chassis::getDistanceToTarget))
//                                .withTimeout(1.5))
//                    //.andThen(chassis.pathCommand("Hub to Climb Line-Up",startingPoints))
//                .withName(name);
//
//        return new AutoPath(name, depotAuto, startingPoints, pathPoses);
//    }

    //not a strategic auto :( Works, though.
//    private AutoPath getTrenchAuto(boolean mirrored) {
//        String name = "Trench Auto";
//        ArrayList<Pose2d> startingPoints = new ArrayList<>();
//        ArrayList<Pose2d> pathPoses = new ArrayList<>();
//        Command trenchAuto =
//                chassis.pathCommand("Start to Shoot", startingPoints, pathPoses, mirrored)
//                            .alongWith(collector.zeroCollectorCommand())
//                            .alongWith(shooter.zeroHoodCommand())
//                            .alongWith(climber.zeroClimberCommand())
//                            //will zero regardless of if the robot has already zeroed, because
//                            //we want to test how an auto will work in a match and auto will be called
//                            //first and only once, so it isn't a problem for actual matches
//                        .andThen((shooter.aimShooter(chassis::getDistanceToTarget)
//                            .alongWith(indexer.index(chassis::getDistanceToTarget)))
//                                .withTimeout(1.5))
//                        .andThen(chassis.pathCommand("Shoot to Center", startingPoints, pathPoses, mirrored))
//                        .andThen(collector.deploy())
//                        .andThen(chassis.pathCommand("Collect Center", startingPoints, pathPoses, mirrored)
//                                .raceWith(collector.collect()))
//                        .andThen(collector.stow())
//                        .andThen(chassis.pathCommand("Center to Shoot", startingPoints, pathPoses, mirrored))
//                        .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
//                                .alongWith(indexer.index(chassis::getDistanceToTarget))
//                            .withTimeout(1.5))
//                        .withName(name);
//        return new AutoPath(name, trenchAuto, startingPoints, pathPoses);
//    }

    private AutoPath getHalfFieldOurSideCollectAuto(boolean mirrored) {
        String name = "Half Field Our Side Collect Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();
        Command halfFieldCollectAuto =
            chassis.pathCommand("Start to Plow Ourside Center", startingPoints, pathPoses, mirrored)
                .raceWith(collector.zeroCollectorCommand()
                    .andThen(collector.deploy())
                    .andThen(collector.collect()))
                .alongWith(shooter.zeroHoodCommand())
                .alongWith(climber.zeroClimberCommand())
            .andThen(chassis.pathCommand("Ourside Center to Shoot", startingPoints, pathPoses, mirrored))
            .andThen(shooter.aimShooter(chassis::getPose)
                .alongWith(chassis.aimChassis(shooter::isProtected)))
            .andThen(Commands.waitSeconds(1.5))
            .andThen(indexer.index(shooter::isProtected))
                .raceWith(Commands.waitSeconds(5))
            .andThen(collector.tushPush())
                .raceWith(Commands.waitSeconds(2))
            .andThen(shooter.turnOff()
                .alongWith(collector.deploy()))
            .andThen(chassis.pathCommand("Shoot to Hub", startingPoints, pathPoses, mirrored)
                .alongWith(collector.collect()))
            .andThen(chassis.pathCommand("Hub to Shoot", startingPoints, pathPoses, mirrored))
            .andThen(shooter.aimShooter(chassis::getPose)
                .alongWith(chassis.aimChassis(shooter::isProtected)))
            .andThen(Commands.waitSeconds(1.5))
            .andThen(indexer.index(shooter::isProtected))
                .raceWith(Commands.waitSeconds(5))
            .andThen(collector.tushPush()
                .raceWith(Commands.waitSeconds(2)))
            .andThen(collector.idle()
                .alongWith(shooter.turnOff()))
            .withName(name);

        return new AutoPath(name, halfFieldCollectAuto, startingPoints, pathPoses);
    }

  /*  private AutoPath getHalfFieldCenterLineCollectAuto(boolean mirrored) {
       String name = "Half Field Center Line Collect Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();
        Command halfFieldCollectAuto =
                chassis.pathCommand("Start to Plow Center", startingPoints, pathPoses, mirrored)
                        .raceWith(collector.zeroCollectorCommand()
                            .andThen(collector.deploy())
                                .andThen(collector.collect()))
                        .alongWith(shooter.zeroHoodCommand())
                        .alongWith(climber.zeroClimberCommand())
                        //will zero regardless of if the robot has already zeroed, because
                        //we want to test how an auto will work in a match and auto will be called
                        //first and only once, so it isn't a problem for actual matches
                        .andThen(collector.stow())
                        .andThen(chassis.pathCommand("Center Line to Shoot", startingPoints, pathPoses, mirrored))
                        .andThen(shooter.aimShooter(chassis::getPose)
                                .alongWith(indexer.index(shooter::isProtected))
                                .withTimeout(1.5))
                        .andThen(collector.deploy())
                        .andThen(chassis.pathCommand("Shoot to Hub", startingPoints, pathPoses, mirrored)
                                .raceWith(collector.collect()))
                        .andThen(collector.stow())
                        .andThen(chassis.pathCommand("Hub to Shoot", startingPoints, pathPoses, mirrored))
                        .andThen(shooter.aimShooter(chassis::getPose)
                                .alongWith(indexer.index(shooter::isProtected))
                                .withTimeout(1.5))
                        .withName(name);

   */

        private AutoPath getHalfFieldCenterLineCollectAuto(boolean mirrored) {
            String name = "Half Field Center Line Collect Auto";
            ArrayList<Pose2d> startingPoints = new ArrayList<>();
            ArrayList<Pose2d> pathPoses = new ArrayList<>();
            Command halfFieldCollectAuto =
                    chassis.pathCommand("Collect balls at center line", startingPoints, pathPoses, mirrored)
                            .raceWith(collector.zeroCollectorCommand()
                                    .andThen(collector.deploy())
                                    .andThen(collector.collect()))
                            .alongWith(shooter.zeroHoodCommand())
                            .alongWith(climber.zeroClimberCommand())
                            //will zero regardless of if the robot has already zeroed, because
                            //we want to test how an auto will work in a match and auto will be called
                            //first and only once, so it isn't a problem for actual matches
                            .andThen(collector.stow())
                            .andThen(chassis.pathCommand("Collect balls toward hub", startingPoints, pathPoses, mirrored))
                            .andThen(shooter.aimShooter(chassis::getPose)
                                    .alongWith(indexer.index(shooter::isProtected))
                                    .withTimeout(1.5))
                            .withName(name);





    //version that didn't work but I'm keeping it until we physically run this auto
//        chassis.pathCommand("Start to Center Line", startingPoints, pathPoses, mirrored)
//                    .alongWith(collector.zeroCollectorCommand())
//                    .alongWith(shooter.zeroHoodCommand())
//                    .alongWith(climber.zeroClimberCommand())
//                    //will zero regardless of if the robot has already zeroed, because
//                    //we want to test how an auto will work in a match and auto will be called
//                    //first and only once, so it isn't a problem for actual matches
//                .andThen(chassis.pathCommand("Center Line Plow", startingPoints, pathPoses))
//                    .raceWith(collector.collect())
//                .andThen(chassis.pathCommand("Center Line to Shoot", startingPoints, pathPoses))
//                .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
//                    .alongWith(indexer.index(chassis::getDistanceToTarget))
//                        .withTimeout(1.5))
//                .andThen(chassis.pathCommand("Center Line Shoot to Collect Hub", startingPoints, pathPoses))
//                    .raceWith(collector.collect())
//                .andThen(chassis.pathCommand("Collect Hub to Shoot", startingPoints, pathPoses))
//                .andThen(shooter.aimShooter(chassis::getDistanceToTarget)
//                    .alongWith(indexer.index(chassis::getDistanceToTarget))
//                        .withTimeout(1.5))
//                .withName(name);
        return new AutoPath(name, halfFieldCollectAuto, startingPoints, pathPoses);
    }

    private AutoPath getAcrossFieldOurSideCollectAuto(boolean mirrored) {
        String name = "Across Field Our Side Collect Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();
        Command halfFieldCollectAuto =
                chassis.pathCommand("Start to Ourside Center", startingPoints, pathPoses, mirrored)
                        .alongWith(collector.zeroCollectorCommand())
                        .alongWith(shooter.zeroHoodCommand())
                        .alongWith(climber.zeroClimberCommand())
                        .andThen(collector.deploy())
                        //will zero regardless of if the robot has already zeroed, because
                        //we want to test how an auto will work in a match and auto will be called
                        //first and only once, so it isn't a problem for actual matches
                        .andThen(chassis.pathCommand("REPLACE - smth going across the field", startingPoints, pathPoses, mirrored)
                                .raceWith(collector.collect()))
                        .andThen(collector.stow())
                        .andThen(chassis.pathCommand("Ourside Center to Shoot", startingPoints, pathPoses, mirrored))
                        .andThen(shooter.aimShooter(chassis::getPose)
                                .alongWith(indexer.index(shooter::isProtected))
                                .withTimeout(1.5))
                        .andThen(collector.deploy())
                        .andThen(chassis.pathCommand("Shoot to Hub", startingPoints, pathPoses, mirrored)
                                .raceWith(collector.collect()))
                        .andThen(collector.stow())
                        .andThen(chassis.pathCommand("Hub to Shoot", startingPoints, pathPoses, mirrored))
                        .andThen(shooter.aimShooter(chassis::getPose)
                                .alongWith(indexer.index(shooter::isProtected))
                                .withTimeout(1.5))
                        .withName(name);
        return new AutoPath(name, halfFieldCollectAuto, startingPoints, pathPoses);
    }

    // private AutoPath getShootingPositionAuto(boolean mirrored) {
    //     String name = "Shooting position Auto";
    //     ArrayList<Pose2d> startingPoints = new ArrayList<>();
    //     ArrayList<Pose2d> pathPoses = new ArrayList<>();
    //     Command shootingPositionAuto =
    //             chassis.pathCommand("Collect balls and go to a shooting postion",
    //                     startingPoints, pathPoses, mirrored).
    //                     alongWith(collector.zeroCollectorCommand())
    //                     .alongWith(shooter.zeroHoodCommand())
    //                     .alongWith(climber.zeroClimberCommand())
    //                     .andThen(chassis.pathCommand("Move to new shooting position", startingPoints,
    //                             pathPoses, mirrored))
    //                     .alongWith(collector.zeroCollectorCommand())
    //                     .alongWith(shooter.zeroHoodCommand())
    //                     .alongWith(climber.zeroClimberCommand());
    //     return new AutoPath(name, shootingPositionAuto, startingPoints, pathPoses);

    // }

    record AutoPath(String name, Command autoCommand, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses) {
        //No-op
        AutoPath() {
            this ("nothingburger", Commands.none().withName("nothingburger"), new ArrayList<>(), new ArrayList<>());
        }

        AutoPath(String name, Command autoCommand, ArrayList<Pose2d> startingPoints) {
            this(name, autoCommand, startingPoints, new ArrayList<>());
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
