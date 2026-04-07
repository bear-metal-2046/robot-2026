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
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;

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

        autoChooser.addOption("ANTI-DISRUPT - Our Side Near Collect Auto (Depot Side)", getOurSideNearCollectAuto(true));
        autoChooser.addOption("ANTI-DISRUPT - Our Side Near Collect Auto (Outpost Side)", getOurSideNearCollectAuto(false));
        
        autoChooser.addOption("Bootleg Citrus Auto (Depot Side)", bootlegCitrusAuto(true));
        autoChooser.addOption("Bootleg Citrus Auto (Outpost Side)", bootlegCitrusAuto(false));
        
        autoChooser.addOption("Bootleg Cheezy Auto (Depot Side)", bootlegCheezyAuto(true));
        autoChooser.addOption("Bootleg Cheezy Auto (Outpost Side)", bootlegCheezyAuto(false));

        autoChooser.addOption("Bootleg Bear Metal Auto (Depot Side)", bootlegCheezyDepotAuto(true));
        
        autoChooser.addOption("Are you faster than the bear? (Outpost Side)", bootlegBearBumpAuto(false));
        autoChooser.addOption("Are you faster than the bear? (Depot Side)", bootlegBearBumpAuto(true));

        autoChooser.addOption("Speedy Trench (Outpost Side)", bootlegBearTrenchAuto(false));
        autoChooser.addOption("Speedy Trench (Depot Side)", bootlegBearTrenchAuto(true));

        autoChooser.addOption("Compatible Trench (Outpost Side)", compatibleTrenchWithDepotTrenchShootAuto(false));
        autoChooser.addOption("Compatible Trench (Depot Side)", compatibleTrenchWithDepotTrenchShootAuto(true));

        autoChooser.addOption("Compatible Return To Bump (Outpost Side)", compatibleReturnToBumpWithDepotBumpShootAuto(false));
        autoChooser.addOption("Compatible Return To Bump (Depot Side)", compatibleReturnToBumpWithDepotBumpShootAuto(true));

        autoChooser.addOption("Compatible Double Bump (Outpost Side)", compatibleStayAtBumpWithDepotBumpShootAuto(false));
        autoChooser.addOption("Compatible Double Bump (Depot Side)", compatibleStayAtBumpWithDepotBumpShootAuto(true));

        autoChooser.addOption("Compatible Trench (Outpost Side)", compatibleTrenchWithDepotBumpShootAuto(false));
        autoChooser.addOption("Compatible Trench (Depot Side)", compatibleTrenchWithDepotBumpShootAuto(true));

        autoChooser.addOption("Compatible Return To Bump (Outpost Side)", compatibleReturnToBumpWithDepotTrenchShootAuto(false));
        autoChooser.addOption("Compatible Return To Bump (Depot Side)", compatibleReturnToBumpWithDepotTrenchShootAuto(true));

        autoChooser.addOption("Compatible Double Bump (Outpost Side)", compatibleStayAtBumpWithDepotTrenchShootAuto(false));
        autoChooser.addOption("Compatible Double Bump (Depot Side)", compatibleStayAtBumpWithDepotTrenchShootAuto(true));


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
            }
            }
        );

        // In case the auto doesn't get reselected, reset to the starting position before a new one is selected.
        autoChooser.getSelected().resetToStartingPosition(chassis);
        logSelectedPath(autoChooser.getSelected());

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
        chassis.getElasticFieldVisualizer().getObject("autoTrajectory").setPoses(poses);
        org.littletonrobotics.junction.Logger.recordOutput("Auto/SelectedPath", poses);
    }
    
    //Auto path helpers
    private Command startToPlow(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(collector.zeroCollectorCommand().andThen(collector.deploy())
                .andThen(collector.deploy())
                .andThen(collector.collect()))
            .alongWith(shooter.zeroHoodCommand())
            .alongWith(climber.zeroClimberCommand());
    }

    private Command plowToShoot(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(shooter.spinupShooter(chassis::getPose))
            .andThen(shoot(5, 1.5));
    }

    private Command shootToCollect(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(collector.collect());
    }

    private Command returnToShoot(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
                .raceWith(shooter.spinupShooter(chassis::getPose))
                .andThen(shoot(10, 0.5));
    }

    private Command startToShoot(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored, double timeoutSeconds) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored).withTimeout(10)
            .alongWith(Commands.waitSeconds(1)
                .andThen(chassis.enableCurrentLimits()))
            .raceWith(collector.zeroCollectorCommand().andThen(collector.deploy())
                    .andThen(collector.collect()))
            .raceWith(shooter.zeroHoodCommand()
                .andThen(shooter.spinupShooter(chassis::getPose)))

            .andThen(shoot(timeoutSeconds, 0.5));
    }

   private Command startToShoot(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored, double timeoutSeconds, double collectorDeployWait) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored).withTimeout(10)
            .raceWith(collector.zeroCollectorCommand().andThen(Commands.waitSeconds(collectorDeployWait)).andThen(collector.deploy())
                .andThen(collector.collect()))
            .raceWith(shooter.zeroHoodCommand()
                .andThen(shooter.spinupShooter(chassis::getPose)))
            .andThen(shoot(timeoutSeconds, 1.0));
    }

    private Command collectToShoot(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(collector.collect())
            .raceWith(shooter.spinupShooter(chassis::getPose))
            .andThen(shoot(3.5, 1.0));
    }

    private Command collectWithoutShooting(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(collector.collect())
            .raceWith(shooter.spinupShooter(chassis::getPose));
    }

    private Command shootOnTheMove(String name, ArrayList<Pose2d> startingPoints, ArrayList<Pose2d> pathPoses, boolean mirrored) {
        return chassis.pathCommand(name, startingPoints, pathPoses, mirrored)
            .raceWith(collector.collect().alongWith(shootContinuously()));
    }

    // Auto path definitions
    private AutoPath getOurSideNearCollectAuto(boolean mirrored) {
        String name = "ANTI DISRUPT - Our Side Near Collect Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();      

        Command NearCollectAuto = Commands.sequence(
            Commands.waitSeconds(0.5), 
            startToPlow("Start to Plow Ourside Near", startingPoints, pathPoses, mirrored), 
            plowToShoot("Ourside Near to Shoot", startingPoints, pathPoses, mirrored), 
            shootToCollect("Shoot to Depot", startingPoints, pathPoses, mirrored),
            returnToShoot("Depot to Shoot", startingPoints, pathPoses, mirrored))
                .withName(name).withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, NearCollectAuto, startingPoints, pathPoses);
    }

    private AutoPath getHalfFieldOurSideCollectAuto(boolean mirrored) {
        String name = "Half Field Our Side Collect Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command halfFieldCollectAuto = Commands.sequence(
            startToPlow("Start to Plow Ourside Center", startingPoints, pathPoses, mirrored), 
            plowToShoot("Ourside Center to Shoot", startingPoints, pathPoses, mirrored),
            shootToCollect("Shoot to Depot", startingPoints, pathPoses, mirrored),
            returnToShoot("Depot to Shoot", startingPoints, pathPoses, mirrored))
                .withName(name)
                    .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, halfFieldCollectAuto, startingPoints, pathPoses);
    }

    private AutoPath bootlegCheezyAuto(boolean mirrored) {
        String name = "Bootleg Cheezy Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegCheezyAuto = Commands.sequence(
            startToShoot("Cheezy First Swipe", startingPoints, pathPoses, mirrored,3.5),
            collectToShoot("Cheezy Second Swipe", startingPoints, pathPoses, mirrored),
            collectWithoutShooting("Cheezy Final Swipe", startingPoints, pathPoses, mirrored))
                .withName(name)
                    .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
        
        return new AutoPath(name, bootlegCheezyAuto, startingPoints, pathPoses);
        
    }

    private AutoPath bootlegCheezyDepotAuto(boolean mirrored) {
        String name = "Bootleg Bear Metal Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegCheezyAuto = Commands.sequence(
            startToShoot("Cheezy First Swipe", startingPoints, pathPoses, mirrored, 3),
            collectWithoutShooting("Cheezy Second Swipe", startingPoints, pathPoses, mirrored),
            shootOnTheMove("Cheezy Depot", startingPoints, pathPoses, mirrored),
            shoot(5, 0.5))
                .withName(name)
                    .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
        
        return new AutoPath(name, bootlegCheezyAuto, startingPoints, pathPoses);
        
    }

    private AutoPath bootlegCitrusAuto(boolean mirrored) {
        String name = "Bootleg Citrus Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegCitrusAuto = Commands.sequence(
            startToShoot("Citrus First Swipe", startingPoints, pathPoses, mirrored, 3.5),
            collectToShoot("Citrus Second Swipe", startingPoints, pathPoses, mirrored),
            collectWithoutShooting("Citrus Final Swipe", startingPoints, pathPoses, mirrored))
                .withName(name)
                    .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
        
        
        return new AutoPath(name, bootlegCitrusAuto, startingPoints, pathPoses);
    }
    private AutoPath bootlegBearBumpAuto(boolean mirrored) {
        String name = "Bootleg Bear Bump Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegBearBumpAuto = Commands.sequence(
            startToShoot("Bear Bump First Swipe", startingPoints, pathPoses, mirrored, 3.5),
            collectToShoot("Citrus Second Swipe", startingPoints, pathPoses, mirrored),
            collectWithoutShooting("Citrus Final Swipe", startingPoints, pathPoses, mirrored))
                .withName(name)
                    .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
        
        
        return new AutoPath(name, bootlegBearBumpAuto, startingPoints, pathPoses);
    }

    private AutoPath bootlegBearTrenchAuto(boolean mirrored) {
        String name = "Bootleg Bear Trench Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegBearTrenchAuto = Commands.sequence(
                startToShoot("Bear Trench First Swipe", startingPoints, pathPoses, mirrored, 3.5),
                collectToShoot("Citrus Second Swipe", startingPoints, pathPoses, mirrored),
                collectWithoutShooting("Citrus Final Swipe", startingPoints, pathPoses, mirrored))
                    .withName(name)
                        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegBearTrenchAuto, startingPoints, pathPoses);
    }

    private AutoPath compatibleTrenchWithDepotTrenchShootAuto(boolean mirrored) {
        String name = "Compatible Trench Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegTrenchAuto = Commands.sequence(
                startToShoot("Compatable First Swipe Start Bump", startingPoints, pathPoses, mirrored, 3.5),
                shootToCollect("Compatable trench shoot to depot", startingPoints, pathPoses, mirrored),
                returnToShoot("Compatable Depot to Trench Shoot", startingPoints, pathPoses, mirrored))
                        .withName(name)
                        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

                return new AutoPath(name, bootlegTrenchAuto, startingPoints, pathPoses);
    }

    private AutoPath compatibleReturnToBumpWithDepotBumpShootAuto(boolean mirrored) {
        String name = "Compatible return To Bump Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegReturnToBumpAuto = Commands.sequence(
                        startToShoot("Compatable First Swipe End bump", startingPoints, pathPoses, mirrored, 3.5),
                        shootToCollect("Compatable Bump shoot to depot", startingPoints, pathPoses, mirrored),
                        returnToShoot("Compatable Depot to Bump Shoot", startingPoints, pathPoses, mirrored))
                .withName(name)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegReturnToBumpAuto, startingPoints, pathPoses);

    }

    private AutoPath compatibleStayAtBumpWithDepotBumpShootAuto(boolean mirrored) {
        String name = "Compatible Stay at Bump Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegDoubleBumpAuto = Commands.sequence(
                        startToShoot("Compatable First Swipe Two Bump", startingPoints, pathPoses, mirrored, 3.5),
                        shootToCollect("Compatable Bump shoot to depot", startingPoints, pathPoses, mirrored),
                        returnToShoot("Compatable Depot to Bump Shoot", startingPoints, pathPoses, mirrored))
                .withName(name)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegDoubleBumpAuto, startingPoints, pathPoses);

    }

    private AutoPath compatibleTrenchWithDepotBumpShootAuto(boolean mirrored) {
        String name = "Compatible Trench Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegTrenchAuto = Commands.sequence(
                        startToShoot("Compatable First Swipe Start Bump", startingPoints, pathPoses, mirrored, 3.5),
                        shootToCollect("Compatable trench shoot to depot", startingPoints, pathPoses, mirrored),
                        returnToShoot("Compatable Depot to Bump Shoot", startingPoints, pathPoses, mirrored))
                .withName(name)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegTrenchAuto, startingPoints, pathPoses);
    }

    private AutoPath compatibleReturnToBumpWithDepotTrenchShootAuto(boolean mirrored) {
        String name = "Compatible return To Bump Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegReturnToBumpAuto = Commands.sequence(
                        startToShoot("Compatable First Swipe End bump", startingPoints, pathPoses, mirrored, 3.5),
                        shootToCollect("Compatable Bump shoot to depot", startingPoints, pathPoses, mirrored),
                        returnToShoot("Compatable trench shoot to depot", startingPoints, pathPoses, mirrored))
                .withName(name)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegReturnToBumpAuto, startingPoints, pathPoses);

    }

    private AutoPath compatibleStayAtBumpWithDepotTrenchShootAuto(boolean mirrored) {
        String name = "Compatible Stay at Bump Auto";
        ArrayList<Pose2d> startingPoints = new ArrayList<>();
        ArrayList<Pose2d> pathPoses = new ArrayList<>();

        Command bootlegDoubleBumpAuto = Commands.sequence(
                        startToShoot("Compatable First Swipe Two Bump", startingPoints, pathPoses, mirrored, 3.5),
                        shootToCollect("Compatable Bump shoot to depot", startingPoints, pathPoses, mirrored),
                        returnToShoot("Compatable trench shoot to depot", startingPoints, pathPoses, mirrored))
                .withName(name)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

        return new AutoPath(name, bootlegDoubleBumpAuto, startingPoints, pathPoses);

    }

    
    private Command shootContinuously() {
        Command aimShooter = shooter.aimShooter(chassis::getSOTMAdjustedPose, chassis::getPose);

        Command aimChassis = chassis.aimChassis(shooter.isPassing(), shooter.isBackward());

        Command index = indexer.index(shooter.isPassing()).raceWith(Commands.waitSeconds(0.5).andThen(Commands.waitUntil(indexer.isMoving().negate().debounce(0.1))))
            .andThen(indexer.eject().withTimeout(0.5)).repeatedly();

        return Commands.parallel(
                    aimShooter, 
                    aimChassis, 
                    Commands.waitUntil(shooter.isAtTargetSpeed().and(chassis.isAtShootingAngle()))
                        .andThen(index));
    }

    private Command shoot(double timeoutSeconds, double tushPushWait) {
        Command aimShooter = shooter.aimShooter(chassis::getSOTMAdjustedPose, chassis::getPose);

        Command aimChassis = chassis.autoAimChassis(shooter.isPassing());

        Command index = indexer.index(shooter.isPassing()).raceWith(Commands.waitSeconds(0.5).andThen(Commands.waitUntil(indexer.isMoving().negate().debounce(0.1))))
            .andThen(indexer.eject().withTimeout(0.5)).repeatedly();

        return Commands.parallel(
                    aimShooter, 
                    aimChassis, 
                    Commands.waitUntil(shooter.isAtTargetSpeed().and(chassis.isAtShootingAngle()))
                        .andThen(index.alongWith(Commands.waitSeconds(tushPushWait).andThen(collector.tushPush()))))
                .withTimeout(timeoutSeconds);
    }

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
