package org.tahomarobotics.robot.util;

import java.util.Arrays;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class RobotOrchestra {
    Orchestra orchestra;
    int playCount = 0;

    public RobotOrchestra(TalonFX... motors) {
        this.orchestra = new Orchestra(Arrays.asList(motors));
    }

    public RobotOrchestra() {
        this.orchestra = new Orchestra();
    }

    public void addMotors(TalonFX... motors) {
        for (TalonFX motor : motors) {
            orchestra.addInstrument(motor);
        }
    }

    private void play(OrchestraSound sound) {
        playCount++;
        orchestra.loadMusic(sound.filePath);
        orchestra.play();
    }

    private void stop() {
        orchestra.stop();
    }

    public boolean hasPlayed() {
        return playCount > 0;
    }

    public Command playSoundCommand(OrchestraSound sound) {
        return Commands.runOnce(() -> play(sound)).andThen(Commands.waitSeconds(sound.length)).andThen(this::stop)
            .ignoringDisable(true).withName("Play " + sound.name());
    }

    public enum OrchestraSound {
        STARTUP("mice_on_venus.chrp", 5);

        String filePath;
        double length;

        OrchestraSound(String filePath, double length) {
            this.filePath = filePath;
            this.length = length;
        }
    }
}
