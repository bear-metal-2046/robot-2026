package org.tahomarobotics.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public abstract class SysIDChooser {
    private static final SendableChooser<SysIdRoutine> sendableChooser = new SendableChooser<>();

    public static void register(String name, SysIdRoutine routine) {
        sendableChooser.addOption(name, routine);
        SmartDashboard.putData("Sys ID Chooser", sendableChooser);
    }
    public static SysIdRoutine getChosenRoutine() {
        return sendableChooser.getSelected();
    }
}
