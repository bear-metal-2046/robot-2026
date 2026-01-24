package org.tahomarobotics.robot.hopper;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.NeutralOut;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.hopper.HopperConstants.HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY;
import static org.tahomarobotics.robot.hopper.HopperConstants.SET_ANGULAR_VELOCITY_DEFAULT;

public class Hopper {
    private final HopperSubsystem hopper;

    private final Trigger isOffTrigger;
    private boolean isOff = true;

    public Hopper() {
        this(new HopperSubsystem());
    }

    public Hopper(HopperSubsystem hopperSubsystem) {
        this.hopper = hopperSubsystem;

        isOffTrigger = new Trigger(() -> isOff);
    }

    public Command sysIdQuasistaticForward() {
        return HopperSubsystem.getSysIdRoutine().quasistatic(SysIdRoutine.Direction.kForward);
    }

    public Command sysIdQuasistaticReverse() {
        return HopperSubsystem.getSysIdRoutine().quasistatic(SysIdRoutine.Direction.kReverse);
    }

    public Command sysIdDynamicForward() {
        return HopperSubsystem.getSysIdRoutine().dynamic(SysIdRoutine.Direction.kForward);
    }

    public Command sysIdDynamicReverse() {
        return HopperSubsystem.getSysIdRoutine().dynamic(SysIdRoutine.Direction.kReverse);
    }

    Command signalLoggerStart() {
        return Commands.runOnce(SignalLogger::start);
    }

    Command signalLoggerStop() {
        return Commands.runOnce(SignalLogger::stop);
    }



    public Command turnOn(){
        return hopper.runOnce(()->{hopper.setAngularVelocity(
                RotationsPerSecond.of(SmartDashboard.getNumber(
                        HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY,SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond))));
                isOff = false;
        });
    }

    public Command turnOff(){
        return hopper.runOnce(() -> {
                hopper.stopMotor();
                isOff = true;
        });
    }

    public Trigger isOff() {
        return isOffTrigger;
    }

}