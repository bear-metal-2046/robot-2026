package org.tahomarobotics.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public abstract class SysIDChooser {
    private static final SendableChooser<SysIdRoutine> sendableChooser = new SendableChooser<>();

    static void addRoutine(String name, SysIdRoutine routine) {
        sendableChooser.addOption(name, routine);
    }
    static SysIdRoutine getChosenRoutine() {
        return null;
    }
}
