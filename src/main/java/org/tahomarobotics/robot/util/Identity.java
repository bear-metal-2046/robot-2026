package org.tahomarobotics.robot.util;

import org.tinylog.Logger;

import java.net.NetworkInterface;
import java.util.Enumeration;
import java.util.Locale;

public final class Identity {
    private static RobotIdentity identity;

    public enum RobotIdentity {
        // Put MACs here exactly as logged by this code ("AA:BB:CC:DD:EE:FF").
        COMP_BOT(),
        SHOOTER_BOT("00:80:2F:40:6A:02"),
        CAMERA_BOT("00:80:2F:33:04:F9");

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
    public static RobotIdentity getIdentity() {
        if (identity == null) {
            org.tinylog.Logger.info("Checking for robot identity...");
            try {
                Enumeration<NetworkInterface> e = NetworkInterface.getNetworkInterfaces();
                Logger.info("Mac adresses:");
                while (e.hasMoreElements()) {
                    byte[] mac = e.nextElement().getHardwareAddress();
                    if (mac == null || mac.length == 0) continue;

                    String macStr = formatMac(mac);
                    Logger.info(macStr);
                    for (RobotIdentity id : RobotIdentity.values()) {
                        if (id != RobotIdentity.COMP_BOT && id.matches(macStr)) {
                            identity = id;
                            return id;
                        }
                    }
                }
            } catch (Exception ignored) {
                Logger.error("Couldn't find Robot Identity");
            }

            identity = RobotIdentity.COMP_BOT;
            return RobotIdentity.COMP_BOT;
        } else {
            return identity;
        }
    }

    private static String formatMac(byte[] mac) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < mac.length; i++) {
            sb.append(String.format(Locale.ROOT, "%s%02X", i == 0
                    ? ""
                    : ":", mac[i]));
        }
        return sb.toString();
    }
}