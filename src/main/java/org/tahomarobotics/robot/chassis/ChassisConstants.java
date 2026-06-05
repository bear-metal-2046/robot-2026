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
package org.tahomarobotics.robot.chassis;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import java.util.Map;
import edu.wpi.first.wpilibj.Preferences;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap.ModuleId;
import org.tinylog.Logger;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.*;

import org.tahomarobotics.robot.util.Identity;

public class ChassisConstants {
        public static final double CONTROLLER_ROTATIONAL_SENSITIVITY = 2d;
        public static final double CONTROLLER_TRANSLATIONAL_SENSITIVITY = 1.3d;
        public static final double CONTROLLER_DEADBAND = 0.09d;

        private enum DriveGearRatio {
                        L1(12d), L2(14d), L3(16d);
        
                        public final double driveRatio;
                        public final double couplingRatio;
                        public final double steeringRatio;
        
                        DriveGearRatio(double value) {
                                this.driveRatio = (54d / value) * (25d / 32d) * (30d / 15d);
                                this.couplingRatio = 54d / value;
                                this.steeringRatio = (49d / 7d) * (41d / 11d);
                        }
        }

        public static final double DRIVE_GEAR_RATIO = DriveGearRatio.L1.driveRatio;
        public static final double STEER_GEAR_RATIO = DriveGearRatio.L1.steeringRatio;
        public static final double COUPLING_GEAR_RATIO = DriveGearRatio.L1.couplingRatio;
        // Calculated on nearly fresh tread 4/20/26
        private static final Distance WHEEL_RADIUS = Inches.of(1.9845d);
        private static final double WHEEL_COF = 1.2;

        public static final double SLOW_FACTOR = 4;

        public static final LinearVelocity MAX_AIMING_VELOCITY = MetersPerSecond.of(2.0/SLOW_FACTOR);

        private static final MomentOfInertia ROBOT_MOI = KilogramSquareMeters.of(6.518555);

        private static final SwerveModuleConstants.ClosedLoopOutputType STEER_CLOSED_LOOP_OUTPUT = SwerveModuleConstants.ClosedLoopOutputType.Voltage;
        private static final SwerveModuleConstants.ClosedLoopOutputType DRIVE_CLOSED_LOOP_OUTPUT = SwerveModuleConstants.ClosedLoopOutputType.Voltage;

        private static final Distance TRACK_WIDTH = Inches.of(21.75);
        private static final Distance WHEELBASE = Inches.of(21.75);

        private static final Distance HALF_TRACK_WIDTH = TRACK_WIDTH.div(2d);
        private static final Distance HALF_WHEELBASE = WHEELBASE.div(2d);

        private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60(1);

        public static final DCMotor STEER_MOTOR = new DCMotor(
                        12, 4.05, 275, 1.4,
                        Units.rotationsPerMinuteToRadiansPerSecond(7530), 1);

        public static final LinearVelocity MAX_LINEAR_VELOCITY = MetersPerSecond
                        .of((DRIVE_MOTOR.withReduction(DRIVE_GEAR_RATIO).getSpeed(0, 12.0) * (WHEEL_RADIUS.in(Meters)))/SLOW_FACTOR);
        public static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(2.0/SLOW_FACTOR);

        private static final SwerveModuleConstants.DriveMotorArrangement DRIVE_MOTOR_TYPE = SwerveModuleConstants.DriveMotorArrangement.TalonFX_Integrated;
        private static final SwerveModuleConstants.SteerMotorArrangement STEER_MOTOR_TYPE = SwerveModuleConstants.SteerMotorArrangement.TalonFX_Integrated;
        private static final SwerveModuleConstants.SteerFeedbackType STEER_FEEDBACK_TYPE = SwerveModuleConstants.SteerFeedbackType.FusedCANcoder;

        static final Current DRIVE_SUPPLY_CURRENT_LIMIT_AUTO = Amps.of(80);
        static final Current DRIVE_SUPPLY_CURRENT_LIMIT = Amps.of(39);
        static final Current STEER_SUPPLY_CURRENT_LIMIT = Amps.of(60);

        private static final TalonFXConfiguration DRIVE_MOTOR_CONFIG = new TalonFXConfiguration()
                .withCurrentLimits(new CurrentLimitsConfigs()
                        .withSupplyCurrentLimit(DRIVE_SUPPLY_CURRENT_LIMIT_AUTO)
                        .withSupplyCurrentLowerTime(Seconds.of(0.1))
                        .withSupplyCurrentLowerLimit(DRIVE_SUPPLY_CURRENT_LIMIT_AUTO) // default
                        .withSupplyCurrentLimitEnable(true)) // disable drive current limit by default so we don't use it in auto
                .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake));
        private static final TalonFXConfiguration STEER_MOTOR_CONFIG = new TalonFXConfiguration()
                .withCurrentLimits(new CurrentLimitsConfigs()
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLowerTime(Seconds.of(0.1))
                        .withSupplyCurrentLowerLimit(Amps.of(60))); // default
        private static final CANcoderConfiguration CANCODER_CONFIG = new CANcoderConfiguration();

        public static final PIDConstants TRANSLATION_PID = new PIDConstants(10);
        public static final PIDConstants ROTATION_PID = new PIDConstants(10, 0.3);

        public static final SwerveDrivetrainConstants DRIVETRAIN_CONSTANTS = new SwerveDrivetrainConstants()
                        .withCANBusName(CANBUS_NAME)
                        .withPigeon2Id(PIGEON);

        private static final Current DRIVE_SLIP_CURRENT = Amps.of(120.0);
        
        public static final double HEADING_CONTROL_KP = 10;
        public static final double HEADING_CONTROL_KI = 0;
        public static final double HEADING_CONTROL_KD = 0.3;
        public static final double HEADING_CONTROL_KS = 0;
        public static final double HEADING_CONTROL_KV = 1.5;

        private static final Slot0Configs STEER_GAINS = new Slot0Configs()
                        .withKP(120)
                        .withKI(0)
                        .withKD(0)
                        .withKS(0)
                        .withKV(0)
                        .withKA(0)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

        private static final Slot0Configs DRIVE_GAINS = new Slot0Configs()
                        .withKP(10)
                        .withKI(0)
                        .withKD(0)
                        .withKS(0)
                        .withKV(0.124);

        private static final SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> MODULE_CONSTANTS_FACTORY = new SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                        .withDriveMotorGearRatio(DRIVE_GEAR_RATIO)
                        .withSteerMotorGearRatio(STEER_GEAR_RATIO)
                        .withCouplingGearRatio(COUPLING_GEAR_RATIO)
                        .withWheelRadius(WHEEL_RADIUS)
                        .withSteerMotorGains(STEER_GAINS)
                        .withDriveMotorGains(DRIVE_GAINS)
                        .withSteerMotorClosedLoopOutput(STEER_CLOSED_LOOP_OUTPUT)
                        .withDriveMotorClosedLoopOutput(DRIVE_CLOSED_LOOP_OUTPUT)
                        .withSlipCurrent(DRIVE_SLIP_CURRENT)
                        .withSpeedAt12Volts(MAX_LINEAR_VELOCITY)
                        .withSteerMotorType(STEER_MOTOR_TYPE)
                        .withDriveMotorType(DRIVE_MOTOR_TYPE)
                        .withFeedbackSource(STEER_FEEDBACK_TYPE)
                        .withDriveMotorInitialConfigs(DRIVE_MOTOR_CONFIG)
                        .withSteerMotorInitialConfigs(STEER_MOTOR_CONFIG)
                        .withEncoderInitialConfigs(CANCODER_CONFIG);

        private static final Map<ModuleId, Distance> DISTANCE_X = Map.of(
                        FRONT_LEFT_MODULE, HALF_WHEELBASE,
                        FRONT_RIGHT_MODULE, HALF_WHEELBASE,
                        BACK_LEFT_MODULE, HALF_WHEELBASE.unaryMinus(),
                        BACK_RIGHT_MODULE, HALF_WHEELBASE.unaryMinus());

        private static final Map<ModuleId, Distance> DISTANCE_Y = Map.of(
                        FRONT_LEFT_MODULE, HALF_TRACK_WIDTH,
                        FRONT_RIGHT_MODULE, HALF_TRACK_WIDTH.unaryMinus(),
                        BACK_LEFT_MODULE, HALF_TRACK_WIDTH,
                        BACK_RIGHT_MODULE, HALF_TRACK_WIDTH.unaryMinus());

        private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getModuleConfig(
                        ModuleId moduleId, Angle steerOffset) {

                var swerveModuleConfig = MODULE_CONSTANTS_FACTORY.createModuleConstants(moduleId.steerId(),
                                moduleId.driveId(),
                                moduleId.cancoderId(),
                                steerOffset,
                                DISTANCE_X.get(moduleId),
                                DISTANCE_Y.get(moduleId),
                                false,
                                false,
                                false);

                if (Robot.isSimulation()) {
                        swerveModuleConfig.withSteerMotorGains(new Slot0Configs()
                                        .withKP(70)
                                        .withKI(0)
                                        .withKD(4.5)
                                        .withKS(0)
                                        .withKV(1.91)
                                        .withKA(0)
                                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign));
                }

                return swerveModuleConfig;
        }

        public static final String getModuleOffKey(ModuleId id) {
                return "Chassis/Modules/" + id.moduleName() + "_Offset";
        }

        public static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getModuleConfig(ModuleId moduleId) {
                Angle offset;
                if (Robot.isSimulation()) {
                        offset = Degrees.zero();
                } else if (Preferences.containsKey(getModuleOffKey(moduleId))) {
                        offset = Degrees.of(Preferences.getDouble(getModuleOffKey(moduleId), 0.0));
                } else {
                        Logger.warn("Module " + moduleId.moduleName() + " offset not defined, setting to 0");
                        offset = Degrees.zero();
                }
                return getModuleConfig(moduleId, offset);
        }

        // ---------------------------------------------------------------------------------------
        // simulation defined constants and configuration
        // ---------------------------------------------------------------------------------------
        // Robot physical constants
        private static final Mass BATTERY_MASS = Pounds.of(13.6);
        private static final Mass BUMPER_MASS = Pounds.of(16.0);
        private static final Mass CHASSIS_MASS = Pounds.of(115d);
        private static final Mass ROBOT_MASS = CHASSIS_MASS.plus(BATTERY_MASS).plus(BUMPER_MASS);

        public static final Distance BUMPER_SIZE = Inches.of(34.086);
        private static final MomentOfInertia STEER_INERTIA = KilogramSquareMeters.of(0.05);
        private static final Voltage DRIVE_FRICTION_VOLTAGE = Volts.of(0.25);
        private static final Voltage STEER_FRICTION_VOLTAGE = Volts.of(0.25);

        public static DriveTrainSimulationConfig driveTrainSimulationConfig() {
                return DriveTrainSimulationConfig.Default()
                                .withRobotMass(ChassisConstants.ROBOT_MASS)
                                .withTrackLengthTrackWidth(ChassisConstants.WHEELBASE, ChassisConstants.TRACK_WIDTH)
                                .withGyro(COTS.ofPigeon2())
                                .withSwerveModule(new SwerveModuleSimulationConfig(
                                                DRIVE_MOTOR,
                                                STEER_MOTOR,
                                                DRIVE_GEAR_RATIO,
                                                STEER_GEAR_RATIO,
                                                DRIVE_FRICTION_VOLTAGE,
                                                STEER_FRICTION_VOLTAGE,
                                                WHEEL_RADIUS,
                                                STEER_INERTIA,
                                                WHEEL_COF))
                                .withBumperSize(BUMPER_SIZE, BUMPER_SIZE);
        }

        // ---------------------------------------------------------------------------------------
        // PathPlanner configuration
        // ---------------------------------------------------------------------------------------
        private static final Translation2d FRONT_LEFT_POSITION  = new Translation2d(+HALF_WHEELBASE.in(Meters), +HALF_TRACK_WIDTH.in(Meters));
        private static final Translation2d FRONT_RIGHT_POSITION = new Translation2d(+HALF_WHEELBASE.in(Meters), -HALF_TRACK_WIDTH.in(Meters));
        private static final Translation2d BACK_LEFT_POSITION   = new Translation2d(-HALF_WHEELBASE.in(Meters), +HALF_TRACK_WIDTH.in(Meters));
        private static final Translation2d BACK_RIGHT_POSITION  = new Translation2d(-HALF_WHEELBASE.in(Meters), -HALF_TRACK_WIDTH.in(Meters));
        private static final Translation2d[] MODULE_POSITIONS   = { FRONT_LEFT_POSITION, FRONT_RIGHT_POSITION, BACK_LEFT_POSITION, BACK_RIGHT_POSITION };
        
        public static final RobotConfig PP_RobotConfig = new RobotConfig(
                ROBOT_MASS,
                ROBOT_MOI,
                new ModuleConfig(
                        WHEEL_RADIUS,
                        MAX_LINEAR_VELOCITY,
                        WHEEL_COF,
                        DRIVE_MOTOR,
                        DRIVE_GEAR_RATIO,
                        DRIVE_SUPPLY_CURRENT_LIMIT_AUTO,
                        1),
                        MODULE_POSITIONS);
                        
        public static final LinearAcceleration MAX_ACCELERATION = MetersPerSecondPerSecond.of(6);
        public static final LinearAcceleration MAX_DECELERATION = MetersPerSecondPerSecond.of(-6);
        //required to be in RadiansPerSecondPerSecond unless some additional code changes in ChassisSubsystem
        public static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RadiansPerSecondPerSecond.of(Math.PI * 6);
        public static final AngularAcceleration MAX_ANGULAR_DECELERATION = RadiansPerSecondPerSecond.of(-Math.PI * 6);

        public static final TrapezoidProfile.Constraints CONSTRAINTS = new TrapezoidProfile.Constraints(
                Math.PI * 2, // radians per second
                Math.PI * 3); // meters per second per second

        private static final double NOMINAL_THRESHOLD;
        private static final double CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE;
        private static final double CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE;
        static final Current CHASSIS_FRONT_LEFT_DRIVE_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_LEFT_DRIVE_MAX_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_LEFT_STEER_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_LEFT_STEER_MAX_NOMIAL_CURRENT;

        private static final double CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE;
        private static final double CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE;
        static final Current CHASSIS_FRONT_RIGHT_DRIVE_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_RIGHT_DRIVE_MAX_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_RIGHT_STEER_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_FRONT_RIGHT_STEER_MAX_NOMIAL_CURRENT;

        private static final double CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE;
        private static final double CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE;
        static final Current CHASSIS_BACK_LEFT_DRIVE_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_LEFT_DRIVE_MAX_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_LEFT_STEER_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_LEFT_STEER_MAX_NOMIAL_CURRENT;

        private static final double CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE;
        private static final double CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE;
        static final Current CHASSIS_BACK_RIGHT_DRIVE_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_RIGHT_DRIVE_MAX_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_RIGHT_STEER_MIN_NOMIAL_CURRENT;
        static final Current CHASSIS_BACK_RIGHT_STEER_MAX_NOMIAL_CURRENT;

        static {
            switch (Identity.getIdentity()) {
                case BEARODACTYL:
                    NOMINAL_THRESHOLD = 0.30;
                    CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE = 2.033;
                    CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE = 0.3364;
                    CHASSIS_FRONT_LEFT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE - (CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE + (CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE - (CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE + (CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE = 2.607;
                    CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE = 0.3653;
                    CHASSIS_FRONT_RIGHT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE - (CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE + (CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE - (CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE + (CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE = 1.5788;
                    CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE = 0.3505;
                    CHASSIS_BACK_LEFT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE - (CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE + (CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE - (CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE + (CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE = 2.67;
                    CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE = 0.337;
                    CHASSIS_BACK_RIGHT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE - (CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE + (CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE - (CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE + (CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    break;
                case HINDENBEARG_MK2:
                case SIMULATION:
                default:
                    NOMINAL_THRESHOLD = 0.40;
                    CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE = 2.54;
                    CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE = 0.32;
                    CHASSIS_FRONT_LEFT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE - (CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE + (CHASSIS_FRONT_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE - (CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_LEFT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE + (CHASSIS_FRONT_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE = 2.9;
                    CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE = 0.32;
                    CHASSIS_FRONT_RIGHT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE - (CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE + (CHASSIS_FRONT_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE - (CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_FRONT_RIGHT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE + (CHASSIS_FRONT_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE = 2.53;
                    CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE = 0.32;
                    CHASSIS_BACK_LEFT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE - (CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE + (CHASSIS_BACK_LEFT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE - (CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_LEFT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE + (CHASSIS_BACK_LEFT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));

                    CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE = 2.34;
                    CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE = 0.34;
                    CHASSIS_BACK_RIGHT_DRIVE_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE - (CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_DRIVE_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE + (CHASSIS_BACK_RIGHT_DRIVE_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_STEER_MIN_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE - (CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    CHASSIS_BACK_RIGHT_STEER_MAX_NOMIAL_CURRENT = Amps.of(CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE + (CHASSIS_BACK_RIGHT_STEER_CURRENT_AVERAGE * NOMINAL_THRESHOLD));
                    break;
            }
        }

        static final LinearVelocity MOVING_VELOCITY_THRESHOLD = MetersPerSecond.of(0.01);
        static final AngularVelocity MOVING_ANGULAR_VELOCITY_THRESHOLD = RadiansPerSecond.of(0.01);
}