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
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import java.util.Set;

import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.climber.ClimberIF;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tahomarobotics.robot.hopper.HopperIF;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.ShooterIF;
import org.tahomarobotics.robot.sim.Simulation;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.HubShiftUtil;

public class OI {
    private static final int DRIVER_CONTROLLER_INDEX = 0;
    private static final int MANIP_CONTROLLER_INDEX = 1;

    private final CommandXboxController driverController = new CommandXboxController(DRIVER_CONTROLLER_INDEX);
    private final CommandXboxController manipController = new CommandXboxController(MANIP_CONTROLLER_INDEX);
    private final CollectorIF collector;
    private final Chassis chassis;
    private final ShooterIF shooter;
    private final IndexerIF indexer;
    private final ClimberIF climber;
    private final Simulation simulation;
    private final HopperIF hopper;

    private enum Bindings {
        TELEOP,
        TEST
    }

    private Bindings currentBindings;

    public OI(RobotContainer robotContainer) {

        DriverStation.silenceJoystickConnectionWarning(Robot.isSimulation());
        collector = robotContainer.collector;
        chassis = robotContainer.chassis;
        shooter = robotContainer.shooter;
        indexer = robotContainer.indexer;
        climber = robotContainer.climber;
        simulation = robotContainer.simulation;
        hopper = robotContainer.hopper;
        bindTeleopControls();
    }

    private void bindTeleopControls() {
        currentBindings = Bindings.TELEOP;

        // -- Drive Controller Bindings --

        chassis.bindTeleopDrive(
                driverController::getLeftY,
                driverController::getLeftX,
                driverController::getRightX);

        // Hold RB - Aim Shooter
        driverController.rightBumper().and(driverController.b().negate()).whileTrue(
                shooter.aimShooter(chassis::getSOTMAdjustedPose, chassis::getPose)
                        .alongWith(chassis.aimChassis(shooter.isPassing(), shooter.isBackward())));

        // Hold RB and b - Shoot and Aim Backwards
        driverController.rightBumper().and(driverController.b()).whileTrue(
                shooter.shootBackwards(chassis::getPose)
                    .alongWith(chassis.aimChassis(shooter.isPassing(),shooter.isBackward())));

        // Hold b - Shoot Backwards
        driverController.b().whileTrue(
                shooter.shootBackwards(chassis::getPose));

        // Menu Button - Begin and finish swerve alignment sequence
        //driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));
        // Hold RB and RT - shoots, by turning on the hopper and the indexer motors to feed into the shooter
        driverController.rightTrigger().and(driverController.rightBumper().or(driverController.b()))
                .whileTrue(Commands.waitUntil(shooter.isAtTargetSpeed().and(HubShiftUtil.isHubActive()
                        .or(shooter.isPassing()))).andThen(indexer.index(shooter.isPassing())));

        manipController.b().onTrue(HubShiftUtil.setAllianceWinOverride(true));
        manipController.x().onTrue(HubShiftUtil.setAllianceWinOverride(false));



        // Collector tush push
        driverController.a().whileTrue(collector.tushPush());

        // Menu Button - Begin and finish swerve alignment sequence
        driverController.start().toggleOnTrue(chassis.alignSwerves(driverController.back()));

        // Hold LT - collector rollers
        driverController.leftTrigger().whileTrue(collector.collect());
        // LB - deploy/stow collector
        driverController.leftBumper().onTrue(Commands.either(collector.stow(), collector.deploy(), collector.isDeployed()));

        // Start - Deploy/climb climber
        driverController.start().onTrue(Commands.either(climber.deploy(), climber.climb(), climber.isDeployed().negate()));

        // Left D-Pad - Eject Indexer + Hopper
        driverController.povLeft().whileTrue((hopper.eject().alongWith(indexer.eject())));

        // Down D-Pad - Eject Collector
        driverController.povDown().whileTrue(collector.eject());

        // Bottom Left D-Pad - Eject Collector + Hopper + Indexer
        driverController.pov(235).whileTrue(collector.eject().alongWith(hopper.eject()).alongWith(indexer.eject()));


        // X key - to X the wheels
        driverController.x().whileTrue(chassis.xSwerve());

        // Y Button - Zero Chassis Heading
        driverController.y().onTrue(chassis.zeroHeading());

        // -- Manip Controller Bindings --

        manipController.y().onTrue(Commands.either(chassis.disableAimingInPassingMode(), chassis.enableAimingInPassingMode(), chassis.isAimingInPassingMode()));

        // Up D-Pad - Increase Distance Fudge

        manipController.povUp().onTrue(shooter.increaseFudgeCommand());

        // Down D-Pad - Decrease Distance Fudge

        manipController.povDown().onTrue(shooter.decreaseFudgeCommand());

        // -- Simulation Controller Bindings --

        if (Robot.isSimulation()) {
            simulation.bindControls(driverController);
        }
    }

    public void enterTestMode() {
        currentBindings = Bindings.TEST;

        // save and clear all default commands and button bindings
        AbstractSubsystem.getAllSubsystems().forEach(AbstractSubsystem::clearDefaultCommand);
        CommandScheduler.getInstance().getActiveButtonLoop().clear();
        CommandScheduler.getInstance().cancelAll();


        SignalLogger.setPath("/home/lvuser/logs");
        driverController.rightBumper().onTrue(Commands.runOnce(SignalLogger::start));
        driverController.leftBumper().onTrue(Commands.runOnce(SignalLogger::stop));

        SendableChooser<SysIdRoutine> sendableChooser = new SendableChooser<>();
        AbstractSubsystem.getSysIdRoutines().forEach((name, routine) -> sendableChooser.addOption(name, routine));
        SmartDashboard.putData("SysIdRoutine", sendableChooser);

        driverController.povUp().whileTrue(deferSysId(sendableChooser, r -> r.dynamic(SysIdRoutine.Direction.kForward)));
        driverController.povDown().whileTrue(deferSysId(sendableChooser, r -> r.dynamic(SysIdRoutine.Direction.kReverse)));
        driverController.povLeft().whileTrue(deferSysId(sendableChooser, r -> r.quasistatic(SysIdRoutine.Direction.kReverse)));
        driverController.povRight().whileTrue(deferSysId(sendableChooser, r -> r.quasistatic(SysIdRoutine.Direction.kForward)));

        AbstractSubsystem.getSystemCheckRoutines().forEach((name, routine) -> {
            SmartDashboard.putData(name +" SystemCheck", routine.getCommand());
        });
    }

    public void exitTestMode() {
        if (currentBindings == Bindings.TELEOP) {
            return;
        }

        // restore saved default commands
        AbstractSubsystem.getAllSubsystems().forEach(AbstractSubsystem::restoreDefaultCommand);

        bindTeleopControls();
    }

    private static Command deferSysId(SendableChooser<SysIdRoutine> chooser, java.util.function.Function<SysIdRoutine, Command> factory) {
        return Commands.defer(() -> {
            var selected = chooser.getSelected();
            return selected != null ? factory.apply(selected) : Commands.none();
        }, Set.of());
    }
}