package org.tahomarobotics.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import org.tahomarobotics.robot.shooter.ShooterConstants
;

import static edu.wpi.first.units.Units.Seconds;

public class MatchDataUtil {

    public static double ballTime = ShooterConstants.SHOOT_TOF.in(Seconds);

    public static double RedShift1Start = 130;
    public static double RedShift1End = 105;
    public static double RedShift2Start = 80;
    public static double RedShift2End = 55;

    public static double BlueShift1Start = 105;
    public static double BlueShift1End = 80;
    public static double BlueShift2Start = 55;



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
            return (time <= RedShift1Start - ballTime && time >= RedShift1End - ballTime) ||
                    (time <= RedShift2Start - ballTime && time >= RedShift2End - ballTime);
        }
        else {
            return (time <= BlueShift1Start - ballTime && time >= BlueShift1End - ballTime) ||
                    (time <= BlueShift2Start - ballTime);

        }
    }
}
