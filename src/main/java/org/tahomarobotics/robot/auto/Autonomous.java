package org.tahomarobotics.robot.auto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tinylog.Logger;

public class Autonomous {

    final SendableChooser<Command> autoChooser = new SendableChooser<>();

    private final Chassis chassis;

    public Autonomous(RobotContainer container) {

        chassis = container.chassis;

        autoChooser.addOption("1 Meter Line", chassis.pathCommand("1 Meter Line"));
        autoChooser.addOption("Reverse 1 Meter Line", chassis.pathCommand("Reverse 1 Meter Line"));
        autoChooser.addOption("Square Path", chassis.pathCommand("Square Path"));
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
