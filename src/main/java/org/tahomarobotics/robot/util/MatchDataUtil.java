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

    public static double maxTime = 130;
    public static double minTime = 0;

    public static boolean inTimeWindow(double time, double max, double min) {
        return time <= max - ballTime && time >= min - ballTime;
    }

    public static boolean hubIsActive() {


        double time = DriverStation.getMatchTime();

        if (time < 30 || time > maxTime) {
            return true;
        }

        var getAlliance = DriverStation.getAlliance();
        if(getAlliance.isEmpty()) {
            return false;
        }

        boolean isRed = getAlliance.get() == DriverStation.Alliance.Red;

        if (isRed) {
            return inTimeWindow(time,RedShift1Start - ballTime, RedShift1End - ballTime) ||
                    inTimeWindow(time, RedShift2Start - ballTime, RedShift2End - ballTime);
        }
        else {
            return inTimeWindow(time, BlueShift1Start - ballTime, BlueShift1End - ballTime) ||
                    inTimeWindow(time, BlueShift2Start - ballTime, minTime );
        }
    }
}
