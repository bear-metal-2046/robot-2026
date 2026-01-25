package org.tahomarobotics.robot.util;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import java.util.function.Consumer;

public abstract class SysIDChooser {
    private static final SendableChooser<SysIdRoutine> sendableChooser = new SendableChooser<>();

    public static void register(String name, SysIdRoutine routine) {
        sendableChooser.addOption(name, routine);
        SmartDashboard.putData("Sys ID Chooser", sendableChooser);
    }
    public static SysIdRoutine getChosenRoutine() {
        return sendableChooser.getSelected();
    }

    public static void setOnChange(Consumer<SysIdRoutine> listener) {
        sendableChooser.onChange(listener);
    }
}
