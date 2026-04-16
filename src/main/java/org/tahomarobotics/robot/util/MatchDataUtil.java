package org.tahomarobotics.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

import java.util.Optional;

import static java.awt.Color.red;

public class MatchDataUtil {

    public static boolean hubIsActive() {
        double time = DriverStation.getMatchTime();
        if (time < 30 || time > 130) {
            return true;
        }

        var getAlliance = DriverStation.getAlliance();
        if(getAlliance.isEmpty()) {
            return false;
        }

        boolean isRed = getAlliance.get() == DriverStation.Alliance.Red;

        if (isRed) {
            return (time <= 130 && time >= 105) ||
                    (time <= 80 && time >= 55);
        }
        else {
            return (time <= 105 && time >= 80) ||
                    (time <= 55);

        }
    }
}
