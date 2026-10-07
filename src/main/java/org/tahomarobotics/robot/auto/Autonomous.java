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

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.ArrayList;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.ShooterIF;
import org.tinylog.Logger;

public class Autonomous {
  private static final String CHEEZY_AUTO_NAME = "FULL CHEEZY AUTO";
  private static final String COMPATIBLE_AUTO_NAME = "Compatible Auto";

  public final SendableChooser<String> firstPathChooser = new SendableChooser<>();
  public final SendableChooser<String> secondPathChooser = new SendableChooser<>();
  public final SendableChooser<String> thirdPathChooser = new SendableChooser<>();
  public final SendableChooser<Boolean> sideChooser = new SendableChooser<>();

  private final Chassis chassis;
  private final CollectorIF collector;
  private final ShooterIF shooter;
  private final IndexerIF indexer;

  public Autonomous(RobotContainer container) {
    chassis = container.chassis;
    collector = container.collector;
    shooter = container.shooter;
    indexer = container.indexer;

    // Setup path choosers with working paths
    firstPathChooser.setDefaultOption("nothingburger", "nothingburger");
    firstPathChooser.addOption("Fat Metal 1st", "Bear Bump Greedy");
    firstPathChooser.addOption("Standard 1st", "Bear Bump Standard");
    firstPathChooser.addOption("Fast and Furious 1st", "Playoff First Swipe");
    firstPathChooser.addOption("Anti-VRoom 1st", "Anti VR Swipe");
    firstPathChooser.addOption("FULL CHEEZY AUTO", CHEEZY_AUTO_NAME);
    firstPathChooser.addOption("Compatible Auto", COMPATIBLE_AUTO_NAME);
    firstPathChooser.addOption("Conservative 1st", "Safe Bump Standard");

    secondPathChooser.setDefaultOption("nothingburger", "nothingburger");
    secondPathChooser.addOption("Fat Metal 2nd", "Citrus Second Swipe");
    secondPathChooser.addOption("Malnutrition 2nd", "malnutrition");
    secondPathChooser.addOption("El Gordito 2nd", "griddy");
    secondPathChooser.addOption("the superhub", "super hub");

    thirdPathChooser.setDefaultOption("nothingburger", "nothingburger");
    thirdPathChooser.addOption("Center 3rd", "Citrus Final Swipe");
    thirdPathChooser.addOption(
        "Citrus Anti-Disrupt Final Far Swipe", "Citrus Anti-Disrupt Final Far Swipe");
    thirdPathChooser.addOption("Citrus Final Far Swipe", "Citrus Final Far Swipe");
    thirdPathChooser.addOption("Citrus Final Shallow Swipe", "Citrus Final Shallow Swipe");
    thirdPathChooser.addOption("Final Swipe Trench", "Final Swipe Trench");

    sideChooser.setDefaultOption("Depot Side", true);
    sideChooser.setDefaultOption("Outpost Side", false);

    // Reset auto starting position on alliance change in simulation.
    if (Robot.isSimulation()) {
      new Trigger(() -> DriverStation.getAlliance().orElse(Alliance.Blue).equals(Alliance.Blue))
          .onChange(Commands.runOnce(this::resetStartingPosition).ignoringDisable(true));
    }

    // In case the auto doesn't get reselected, reset to the starting position before a new one is
    // selected.
    resetStartingPosition();

    // Post choosers
    SmartDashboard.putData("First Path Chooser", firstPathChooser);
    SmartDashboard.putData("Second Path Chooser", secondPathChooser);
    SmartDashboard.putData("Third Path Chooser", thirdPathChooser);
    SmartDashboard.putData("Auto Side Chooser", sideChooser);
    SmartDashboard.putNumber("Compatible Delay", 0.0);
    Logger.info("Auto Choosers published to SmartDashboard.");
  }

  public Command refreshSelectedAuto() {
    AutoPath selected = getSelectedAuto();
    resetStartingPosition(selected);
    return getAutonomousCommand(selected);
  }

  public void resetStartingPosition() {
    resetStartingPosition(getSelectedAuto());
  }

  private void resetStartingPosition(AutoPath selected) {
    if (!RobotState.isEnabled()) {
      if (selected == null) {
        Logger.error("Selected AutoPath was null during Autonomous initialization");
        return;
      } else if (selected.startingPoints().isEmpty()) {
        Logger.warn("Selected AutoPath had no starting position reset command.");
        return;
      }
      selected.resetToStartingPosition(chassis);
      logSelectedPath(selected);
    }
  }

  void resetStartingPosition(String newPath) {
    resetStartingPosition();
  }

  void resetStartingPosition(boolean newSide) {
    resetStartingPosition();
  }

  private AutoPath getSelectedAuto() {
    // Override the auto if the full cheezy auto is selected, since it doesn't fit with the other
    // paths.
    if (firstPathChooser.getSelected() == CHEEZY_AUTO_NAME) {
      return bootlegCheezyAuto(sideChooser.getSelected());
    } else if (firstPathChooser.getSelected() == COMPATIBLE_AUTO_NAME) {
      return compatibleAuto(SmartDashboard.getNumber("Compatible Delay", 0.0));
    }
    return getAutoFromPaths(
        firstPathChooser.getSelected(),
        secondPathChooser.getSelected(),
        thirdPathChooser.getSelected(),
        sideChooser.getSelected());
  }

  public Command getAutonomousCommand() {
    return getAutonomousCommand(getSelectedAuto());
  }

  /**
   * Loads the first path of the selected auto so it can be replayed to warm path while disabled.
   */
  public PathPlannerPath loadWarmupPath() {
    String selected = firstPathChooser.getSelected();
    String pathName =
        switch (selected == null ? "" : selected) {
          case CHEEZY_AUTO_NAME -> "Cheezy First Swipe";
          case COMPATIBLE_AUTO_NAME -> "Compatible First Swipe";
          default -> selected;
        };

    if (pathName == null || pathName.isEmpty()) {
      return null;
    }

    try {
      return PathPlannerPath.fromPathFile(pathName);
    } catch (Exception e) {
      Logger.warn("Could not load path '{}' for autonomous warmup: {}", pathName, e.getMessage());
      return null;
    }
  }

  private Command getAutonomousCommand(AutoPath autoPath) {
    Command selected = autoPath.autoCommand();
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

    boolean isRed =
        DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
            == DriverStation.Alliance.Red;

    Pose2d[] poses =
        auto.pathPoses().stream()
            .map(p -> isRed ? FlippingUtil.flipFieldPose(p) : p)
            .toArray(Pose2d[]::new);
    chassis.getElasticFieldVisualizer().getObject("autoTrajectory").setPoses(poses);
    org.littletonrobotics.junction.Logger.recordOutput("Auto/SelectedPath", poses);
  }

  // Auto path helpers

  private Command startToShoot(
      String name,
      ArrayList<Pose2d> startingPoints,
      ArrayList<Pose2d> pathPoses,
      boolean mirrored,
      double timeoutSeconds) {
    return chassis
        .pathCommand(name, startingPoints, pathPoses, mirrored)
        .withTimeout(10)
        .raceWith(
            collector
                .autoZeroCollectorCommand()
                .andThen(collector.deploy())
                .andThen(collector.collect()))
        .raceWith(shooter.zeroHoodCommand().andThen(shooter.spinupShooter(chassis::getPose)))
        .andThen(shoot(timeoutSeconds, 1))
        .finallyDo(chassis::enableCurrentLimits);
  }

  private Command collectToShoot(
      String name,
      ArrayList<Pose2d> startingPoints,
      ArrayList<Pose2d> pathPoses,
      boolean mirrored) {
    return chassis
        .pathCommand(name, startingPoints, pathPoses, mirrored)
        .raceWith(collector.collect())
        .raceWith(shooter.spinupShooter(chassis::getPose))
        .andThen(shoot(2.5, 1));
  }

  private Command collectWithoutShooting(
      String name,
      ArrayList<Pose2d> startingPoints,
      ArrayList<Pose2d> pathPoses,
      boolean mirrored) {
    return chassis
        .pathCommand(name, startingPoints, pathPoses, mirrored)
        .raceWith(collector.collect())
        .raceWith(shooter.spinupShooter(chassis::getPose));
  }

  private AutoPath getAutoFromPaths(String path1, String path2, String path3, boolean mirrored) {
    String name = String.format("Auto: %s, %s, %s", path1, path2, path3);
    ArrayList<Pose2d> startingPoints = new ArrayList<>();
    ArrayList<Pose2d> pathPoses = new ArrayList<>();

    Command autoCommand =
        Commands.sequence(
                startToShoot(path1, startingPoints, pathPoses, mirrored, 2.5),
                collectToShoot(path2, startingPoints, pathPoses, mirrored),
                collectWithoutShooting(path3, startingPoints, pathPoses, mirrored))
            .withName(name)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    return new AutoPath(name, autoCommand, startingPoints, pathPoses);
  }

  private AutoPath bootlegCheezyAuto(boolean mirrored) {
    String name = "Bootleg Cheezy Auto";
    ArrayList<Pose2d> startingPoints = new ArrayList<>();
    ArrayList<Pose2d> pathPoses = new ArrayList<>();

    Command bootlegCheezyAuto =
        Commands.sequence(
                startToShoot("Cheezy First Swipe", startingPoints, pathPoses, mirrored, 3.0),
                collectToShoot("Cheezy Second Swipe", startingPoints, pathPoses, mirrored),
                collectWithoutShooting("Cheezy Final Swipe", startingPoints, pathPoses, mirrored))
            .withName(name)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    return new AutoPath(name, bootlegCheezyAuto, startingPoints, pathPoses);
  }

  private AutoPath compatibleAuto(double waitSeconds) {
    String name = "Compatible Auto";
    ArrayList<Pose2d> startingPoints = new ArrayList<>();
    ArrayList<Pose2d> pathPoses = new ArrayList<>();

    Command compatibleAuto =
        Commands.sequence(
                Commands.waitSeconds(waitSeconds),
                startToShoot("Compatible First Swipe", startingPoints, pathPoses, true, 4.0),
                collectToShoot("Compatible Depot", startingPoints, pathPoses, true),
                collectWithoutShooting("Compatible Final Swipe", startingPoints, pathPoses, true))
            .withName(name)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    return new AutoPath(name, compatibleAuto, startingPoints, pathPoses);
  }

  private Command shoot(double timeoutSeconds, double tushPushWait) {
    Command aimShooter = shooter.aimShooter(chassis::getSOTMAdjustedPose, chassis::getPose);

    Command aimChassis = chassis.autoAimChassis(shooter.isPassing());

    Command index =
        indexer
            .index(shooter.isPassing())
            .raceWith(
                Commands.waitSeconds(0.5)
                    .andThen(Commands.waitUntil(indexer.isMoving().negate().debounce(0.1))))
            .andThen(indexer.eject().withTimeout(0.5))
            .repeatedly();

    return Commands.parallel(
            aimShooter,
            aimChassis,
            Commands.waitUntil(shooter.isAtTargetSpeed().and(chassis.isAtShootingAngle()))
                .andThen(
                    index.alongWith(
                        Commands.waitSeconds(tushPushWait)
                            .andThen(collector.tushPush().repeatedly()))))
        .withTimeout(timeoutSeconds);
  }

  record AutoPath(
      String name,
      Command autoCommand,
      ArrayList<Pose2d> startingPoints,
      ArrayList<Pose2d> pathPoses) {
    // No-op
    AutoPath() {
      this(
          "nothingburger",
          Commands.none().withName("nothingburger"),
          new ArrayList<>(),
          new ArrayList<>());
    }

    AutoPath(String name, Command autoCommand, ArrayList<Pose2d> startingPoints) {
      this(name, autoCommand, startingPoints, new ArrayList<>());
    }

    void resetToStartingPosition(Chassis chassis) {
      if (startingPoints == null) {
        Logger.warn("AutoPath '{}' has no starting points to reset (null)", name);
        return;
      } else if (startingPoints.isEmpty()) {
        Logger.warn("AutoPath '{}' has no starting points to reset (empty)", name);
        return;
      }

      Pose2d originalPose = startingPoints.get(0);
      boolean isRed =
          DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
              == DriverStation.Alliance.Red;
      Pose2d poseToSet = isRed ? FlippingUtil.flipFieldPose(originalPose) : originalPose;

      CommandScheduler.getInstance().schedule(chassis.resetRobotPose(poseToSet));
    }
  }
}
