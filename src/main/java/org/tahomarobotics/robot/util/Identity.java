package org.tahomarobotics.robot.util;

import java.net.NetworkInterface;
import java.util.Enumeration;
import java.util.Locale;

public final class Identity {

    public enum RobotIdentity {
        // Put MACs here exactly as logged by this code ("AA:BB:CC:DD:EE:FF").
        ROBOT_1(),
        ROBOT_2(),
        ROBOT_3(),
        UNKNOWN();

        final String[] macs;

        RobotIdentity(String... macs) {
            this.macs = macs;
        }

        boolean matches(String mac) {
            for (String expected : macs) {
                if (mac.equals(expected)) return true;
            }
            return false;
        }
    }

    private Identity() {}

    /** Detect identity by comparing NIC MACs against the enum's MAC strings. */
    public static RobotIdentity detectRobotIdentity() {
        try {
            Enumeration<NetworkInterface> e = NetworkInterface.getNetworkInterfaces();
            while (e.hasMoreElements()) {
                byte[] mac = e.nextElement().getHardwareAddress();
                if (mac == null || mac.length == 0) continue;

                String macStr = formatMac(mac);
                for (RobotIdentity id : RobotIdentity.values()) {
                    if (id != RobotIdentity.UNKNOWN && id.matches(macStr)) {
                        return id;
                    }
                }
            }
        } catch (Exception ignored) {
        }
        return RobotIdentity.UNKNOWN;
    }

    private static String formatMac(byte[] mac) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < mac.length; i++) {
            sb.append(String.format(Locale.ROOT, "%s%02X", i == 0 ? "" : ":", mac[i]));
        }
        return sb.toString();
    }
}