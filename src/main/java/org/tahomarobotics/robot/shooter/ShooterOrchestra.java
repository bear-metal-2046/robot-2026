package org.tahomarobotics.robot.shooter;

import java.util.Arrays;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class ShooterOrchestra {
    Orchestra orchestra;
    int playCount = 0;

    public ShooterOrchestra(TalonFX... motors) {
        this.orchestra = new Orchestra(Arrays.asList(motors));
    }

    private void play() {
        playCount++;
        orchestra.play();
    }

    private void stop() {
        orchestra.stop();
    }

    public boolean hasPlayed() {
        return playCount > 0;
    }

    public Command playSoundCommand(OrchestraSound sound) {
        return Commands.runOnce(this::play).withTimeout(sound.length).andThen(this::stop);
    }

    enum OrchestraSound {
        STARTUP("mice_on_venus.chrp", 5);

        String filePath;
        double length;

        OrchestraSound(String filePath, double length) {
            this.filePath = filePath;
            this.length = length;
        }
    }
}
