/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class RobotMap {

        public static final int INDEXER_MOTOR_ID = 8;
        public static final int INDEXER_REAR_MOTOR_ID = 10;

        public static final int SECOND_LEFT_SHOOTER_MOTOR_ID = 5;
        public static final int RIGHT_SHOOTER_MOTOR_ID = 6;
        public static final int SECOND_RIGHT_SHOOTER_MOTOR_ID = 20;
        public static final int LEFT_SHOOTER_MOTOR_ID = 7;
        public static final int HOOD_MOTOR_ID = 9;
        



        public static final String CANBUS_NAME = "*";

        public static final int PIGEON = 0;
        public static final int COLLECTOR_LEFT_ROLLER_MOTOR_ID = 15;
        public static final int COLLECTOR_RIGHT_ROLLER_MOTOR_ID = 25;
        public static final int FRONT_HOPPER_MOTOR_ID = 16;
        public static final int BACK_HOPPER_MOTOR_ID = 26;
        public static final int COLLECTOR_RIGHT_PIVOT_MOTOR_ID = 17;
        public static final int COLLECTOR_LEFT_PIVOT_MOTOR_ID = 18;
        public static final int CLIMBER_MOTOR_ID = 19;

        public final static ModuleId FRONT_LEFT_MODULE  = new ModuleId("Front Left Module",  1, 11, 21);
        public final static ModuleId FRONT_RIGHT_MODULE = new ModuleId("Front Right Module", 2, 12, 22);
        public final static ModuleId BACK_LEFT_MODULE   = new ModuleId("Back Left Module",   3, 13, 23);
        public final static ModuleId BACK_RIGHT_MODULE  = new ModuleId("Back Right Module",  4, 14, 24);

        public record ModuleId(String moduleName, int driveId, int steerId, int cancoderId) {
        }

}
