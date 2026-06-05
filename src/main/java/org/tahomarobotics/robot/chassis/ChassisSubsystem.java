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

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.DeviceConstructor;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.util.DriveFeedforwards;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static org.tahomarobotics.robot.RobotMap.*;
import static org.tahomarobotics.robot.chassis.ChassisConstants.*;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.FieldConstants;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap.ModuleId;
import org.tahomarobotics.robot.shooter.ShooterConstants;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.FeedForwardProfiledPIDController;

import static edu.wpi.first.units.Units.*;

public final class ChassisSubsystem extends AbstractSubsystem implements AutoCloseable {

    private Angle[] oldOffsets;
    private final static Angle[] ZERO_OFFSETS = new Angle[] {
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0)
    };

    private final CANBus canivore = new CANBus("*");

    private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;

    private final Map<SwerveModule<?,?,?>, ModuleId> moduleIdMap = new HashMap<>();

    private final ChassisSimulation simulation;
    private boolean isOperatorPerspectiveApplied;
    private final SwerveRequest.ApplyRobotSpeeds applyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();
    private final SwerveRequest.FieldCentric driveFieldCentric = new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private AimingMode aimingMode = AimingMode.NO_AIM;
    private Pose2d aimingTargetPose = AimingMode.HUB.getTargetPose();
    private Rotation2d aimingTargetAngle;
    private Pose2d sotmAdjustedPose = new Pose2d();
    private final SwerveRequest brakeSwerve = new SwerveRequest.Idle();

    private final SlewRateLimiter translationAccelerationLimiter;
    private final SlewRateLimiter rotationAccelerationLimiter;

    private final FeedForwardProfiledPIDController profiledPIDController;

    private SwerveDriveState state;

    private boolean isAimingInPassingMode = true;

    private final Field2d elasticFieldVisualizer = new Field2d();
    Field2d getElasticFieldVisualizer() {return elasticFieldVisualizer;}

    public ChassisSubsystem() {
        this(TalonFX::new, TalonFX::new, CANcoder::new, ChassisConstants.DRIVETRAIN_CONSTANTS,
                ChassisConstants.getModuleConfig(FRONT_LEFT_MODULE),
                ChassisConstants.getModuleConfig(FRONT_RIGHT_MODULE),
                ChassisConstants.getModuleConfig(BACK_LEFT_MODULE),
                ChassisConstants.getModuleConfig(BACK_RIGHT_MODULE));


    }

    ChassisSubsystem(DeviceConstructor<TalonFX> driveMotorConstructor,
                     DeviceConstructor<TalonFX> steerMotorConstructor,
                     DeviceConstructor<CANcoder> encoderConstructor,
                     SwerveDrivetrainConstants drivetrainConstants,
                     SwerveModuleConstants<?, ?, ?>... modules) {

        drivetrain = new SwerveDrivetrain<TalonFX, TalonFX, CANcoder>(
                driveMotorConstructor, steerMotorConstructor, encoderConstructor, drivetrainConstants, modules);

        moduleIdMap.put(drivetrain.getModule(0), FRONT_LEFT_MODULE);
        moduleIdMap.put(drivetrain.getModule(1), FRONT_RIGHT_MODULE);
        moduleIdMap.put(drivetrain.getModule(2), BACK_LEFT_MODULE);
        moduleIdMap.put(drivetrain.getModule(3), BACK_RIGHT_MODULE);

        oldOffsets = new Angle[drivetrain.getModules().length];

        state = drivetrain.getStateCopy();

        aimingTargetAngle = aimingTargetPose.getTranslation().minus(getPose().getTranslation()).getAngle().rotateBy(getOperatorPerspectiveForward());

        simulation = Robot.isSimulation() ? new ChassisSimulation(drivetrain.getPigeon2(), drivetrain.getModules(), this::resetPose) : null;

        registerSysIdRoutine("Chassis Drive", createDriveSysID());
        registerSysIdRoutine("Chassis Steer", createSteerSysID());

        registerSysIdRoutine("Chassis Rotation", createRotationSysID());
        translationAccelerationLimiter = new SlewRateLimiter(
                MAX_ACCELERATION.in(MetersPerSecondPerSecond), MAX_DECELERATION.in(MetersPerSecondPerSecond),Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond));
        rotationAccelerationLimiter = new SlewRateLimiter(
                MAX_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond), MAX_ANGULAR_DECELERATION.in(RadiansPerSecondPerSecond),getSpeeds().omegaRadiansPerSecond);
        profiledPIDController = new FeedForwardProfiledPIDController(HEADING_CONTROL_KP, HEADING_CONTROL_KI, HEADING_CONTROL_KD, HEADING_CONTROL_KS, HEADING_CONTROL_KV, CONSTRAINTS);
        profiledPIDController.enableContinuousInput(-Math.PI, Math.PI);
        profiledPIDController.setTolerance(0.1);

        setUpHeadingPID();

        registerSystemCheckRoutine("Chassis Drive",
                () -> Commands.run(() -> drive(new ChassisSpeeds(
                                MetersPerSecond.of(0), MetersPerSecond.of(0), RotationsPerSecond.of(3d))))
                        .withName("drive motor system check run")
                        .withTimeout(5)
                        .finallyDo(() -> drivetrain.setControl(new SwerveRequest.Idle()))
                        .withName("drive motor system check idle"),
                new SystemCheckMotor("Chassis Front Left Drive",
                        drivetrain.getModule(0).getDriveMotor(),
                        CHASSIS_FRONT_LEFT_DRIVE_MIN_NOMIAL_CURRENT,
                        CHASSIS_FRONT_LEFT_DRIVE_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Front Right Drive",
                        drivetrain.getModule(1).getDriveMotor(),
                        CHASSIS_FRONT_RIGHT_DRIVE_MIN_NOMIAL_CURRENT,
                        CHASSIS_FRONT_RIGHT_DRIVE_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Back Left Drive",
                        drivetrain.getModule(2).getDriveMotor(),
                        CHASSIS_BACK_LEFT_DRIVE_MIN_NOMIAL_CURRENT,
                        CHASSIS_BACK_LEFT_DRIVE_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Back Right Drive",
                        drivetrain.getModule(3).getDriveMotor(),
                        CHASSIS_BACK_RIGHT_DRIVE_MIN_NOMIAL_CURRENT,
                        CHASSIS_BACK_RIGHT_DRIVE_MAX_NOMIAL_CURRENT)
        );

        registerSystemCheckRoutine("Chassis Steer",
                () -> Commands.run(() -> drivetrain.setControl(sysIdSteer.withVolts(Volts.of(2))))
                        .withName("steer motor system check run")
                        .withTimeout(5)
                        .finallyDo(() -> drivetrain.setControl(new SwerveRequest.Idle()))
                        .withName("steer motor systemcheck idle"),
                new SystemCheckMotor("Chassis Front Left Steer",
                        drivetrain.getModule(0).getSteerMotor(),
                        CHASSIS_FRONT_LEFT_STEER_MIN_NOMIAL_CURRENT,
                        CHASSIS_FRONT_LEFT_STEER_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Front Right Steer",
                        drivetrain.getModule(1).getSteerMotor(),
                        CHASSIS_FRONT_RIGHT_STEER_MIN_NOMIAL_CURRENT,
                        CHASSIS_FRONT_RIGHT_STEER_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Back Left Steer",
                        drivetrain.getModule(2).getSteerMotor(),
                        CHASSIS_BACK_LEFT_STEER_MIN_NOMIAL_CURRENT,
                        CHASSIS_BACK_LEFT_STEER_MAX_NOMIAL_CURRENT),

                new SystemCheckMotor("Chassis Back Right Steer",
                        drivetrain.getModule(3).getSteerMotor(),
                        CHASSIS_BACK_RIGHT_STEER_MIN_NOMIAL_CURRENT,
                        CHASSIS_BACK_RIGHT_STEER_MAX_NOMIAL_CURRENT)
        );

        RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> setSupplyCurrentLimitEnabled(true)).withName("Enable Chassis Current Limits on Teleop"));
        RobotModeTriggers.disabled().onFalse(Commands.runOnce(this::resetAccelerationLimiters).withName("Reset Chassis Acceleration Limiters on Disable"));
    }

    public Rotation2d getOperatorPerspectiveForward() {
        return drivetrain.getOperatorForwardDirection();
    }

    private ChassisSpeeds limitAcceleration(ChassisSpeeds speeds) {
        double totalVel = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        double limitedTranslationSpeed = translationAccelerationLimiter.calculate(totalVel);
        double translationScale = Math.abs(totalVel) > 0 ? limitedTranslationSpeed / totalVel : 1;
        
        double limitedRotationSpeed = rotationAccelerationLimiter.calculate(speeds.omegaRadiansPerSecond);
        double rotationScale = Math.abs(speeds.omegaRadiansPerSecond) > 0 ? limitedRotationSpeed / speeds.omegaRadiansPerSecond : 1;
        
        // Detect if both axes are hitting their acceleration limits simultaneously
        // When both are limited, slightly reduce rotation to manage power draw while maintaining responsiveness
        boolean isTranslationLimited = translationScale < 0.99;
        boolean isRotationLimited = rotationScale < 0.99;
        
        if (isTranslationLimited && isRotationLimited) {
            // Both axes are being limited - apply a gentle power budget by reducing rotation slightly
            // This prevents the sailboaty/inverse proportional behavior while keeping both axes responsive
            limitedRotationSpeed *= 0.85;  // Allow 85% of the limited rotation
        }
        
        LinearVelocity limitedTranslationXSpeed = MetersPerSecond.of(speeds.vxMetersPerSecond * translationScale);
        LinearVelocity limitedTranslationYSpeed = MetersPerSecond.of(speeds.vyMetersPerSecond * translationScale);
        AngularVelocity limitedRotationSpeedFinal = RadiansPerSecond.of(limitedRotationSpeed);
        
        Logger.recordOutput("Chassis/Translation Acceleration Limiter Value", translationAccelerationLimiter.lastValue());
        Logger.recordOutput("Chassis/Rotation Acceleration Limiter Value", rotationAccelerationLimiter.lastValue());
        Logger.recordOutput("Chassis/Both Axes Limited", isTranslationLimited && isRotationLimited);
        return new ChassisSpeeds(limitedTranslationXSpeed, limitedTranslationYSpeed, limitedRotationSpeedFinal);
    }

    @Override
    public void subsystemPeriodic() {
        if (!isOperatorPerspectiveApplied || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(allianceColor -> {
                drivetrain.setOperatorPerspectiveForward(allianceColor == Alliance.Red ? Rotation2d.k180deg : Rotation2d.kZero);
                isOperatorPerspectiveApplied = true;
            });
        }

        state = drivetrain.getStateCopy();

        elasticFieldVisualizer.setRobotPose(getPose());
        SmartDashboard.putData(elasticFieldVisualizer);

        Logger.recordOutput("BatteryVoltage", RobotController.getBatteryVoltage());

        Logger.recordOutput("Chassis/OdometryPose", state.Pose);
        Logger.recordOutput("Chassis/PoseAfterTOF", sotmAdjustedPose);
        Logger.recordOutput("Chassis/TargetStates", state.ModuleTargets);
        Logger.recordOutput("Chassis/MeasuredStates", state.ModuleStates);
        Logger.recordOutput("Chassis/MeasuredSpeeds", state.Speeds);
        Logger.recordOutput("Chassis/OdometryPose", state.Pose);
        Logger.recordOutput("Chassis/PoseAfterTOF", sotmAdjustedPose);
        Logger.recordOutput("Chassis/TargetStates", state.ModuleTargets);
        Logger.recordOutput("Chassis/MeasuredStates", state.ModuleStates);
        Logger.recordOutput("Chassis/MeasuredSpeeds", state.Speeds);
        Logger.recordOutput("Chassis/MeasuredTotalSpeed", Math.hypot(state.Speeds.vxMetersPerSecond, state.Speeds.vyMetersPerSecond));

        Logger.recordOutput("Chassis/Drive SupplyCurrent/FL", drivetrain.getModule(0).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Drive SupplyCurrent/FR", drivetrain.getModule(1).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Drive SupplyCurrent/BL", drivetrain.getModule(2).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Drive SupplyCurrent/BR", drivetrain.getModule(3).getDriveMotor().getSupplyCurrent().getValue());

        Logger.recordOutput("Chassis/Drive Voltage/FL", drivetrain.getModule(0).getDriveMotor().getMotorVoltage().getValue());
        Logger.recordOutput("Chassis/Drive Voltage/FR", drivetrain.getModule(1).getDriveMotor().getMotorVoltage().getValue());
        Logger.recordOutput("Chassis/Drive Voltage/BL", drivetrain.getModule(2).getDriveMotor().getMotorVoltage().getValue());
        Logger.recordOutput("Chassis/Drive Voltage/BR", drivetrain.getModule(3).getDriveMotor().getMotorVoltage().getValue());

        Logger.recordOutput("Chassis/Steer SupplyCurrent/FL", drivetrain.getModule(0).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Steer SupplyCurrent/FR", drivetrain.getModule(1).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Steer SupplyCurrent/BL", drivetrain.getModule(2).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Chassis/Steer SupplyCurrent/BR", drivetrain.getModule(3).getSteerMotor().getSupplyCurrent().getValue());

        Logger.recordOutput("Chassis/Chassis Heading", state.Pose.getRotation().getDegrees());
        Logger.recordOutput("Chassis/Target Shooting Angle", aimingTargetAngle.getDegrees());
        Logger.recordOutput("Chassis/Is At Shooting Angle", isAtShootingAngle());

        Logger.recordOutput("Chassis/Aiming Mode", aimingMode.toString());
        Logger.recordOutput("Chassis/Aiming While Passing?", isAimingInPassingMode);
        
        Logger.recordOutput("CANivore/Bus Utilization", canivore.getStatus().BusUtilization);
        Logger.recordOutput("CANivore/Status", canivore.getStatus().Status.getName());

        double aimingHeadingError = Math.abs(aimingTargetAngle.minus(state.Pose.getRotation()).getDegrees());
        Logger.recordOutput("Chassis/Aiming Heading Error", aimingHeadingError);

        // Log trench protection regions
        logTrenchRegions();
    }

    public ChassisSimulation getSimulation() {
        return simulation;
    }

    /**
     * Resets the robot pose along with simulated pose
     */
    public void resetPose(Pose2d pose) {
        drivetrain.resetPose(pose);
        if (simulation != null) {
            simulation.resetPose(pose);
        }
    }

    /*
     * Used to prevent PathPlanner resetting our pose when we start a path.
     * Instead, we reset our pose when the path is selected and then use vision
     * to find our real pose.
     */
    public void dummy(Pose2d pose) {
    }

    public void initAlign() {
        // set coast mode
        setSteerNeutralMode(NeutralModeValue.Coast);

        // save old offsets and set to zero
        oldOffsets = getAndSetOffset(ZERO_OFFSETS);
        org.tinylog.Logger.info("Aligning Swerve Modules");
    }

    private void cancelAlign() {

        // restore brake mode
        setSteerNeutralMode(NeutralModeValue.Brake);

        // restore old offsets
        getAndSetOffset(oldOffsets);
        org.tinylog.Logger.info("Cancelling Swerve Module Alignment");
    }

    private void completeAlign() {

        // restore brake mode
        setSteerNeutralMode(NeutralModeValue.Brake);

        // compute and set new offsets
        Angle[] newOffsets = Arrays.stream(drivetrain.getModules()).map(module -> {
            var angle = module.getCurrentState().angle.getMeasure().unaryMinus();
            // save to preferences
            Preferences.setDouble(ChassisConstants.getModuleOffKey(moduleIdMap.get(module)), angle.in(Degrees));
            return angle;
        }).toArray(Angle[]::new);

        // set new offsets
        getAndSetOffset(newOffsets);
        org.tinylog.Logger.info("Swerve Modules Aligned");
    }

    public Consumer<Boolean> finishAlign() {
        return (canceled) -> {
            if (canceled) {
                cancelAlign();
            } else {
                completeAlign();
            }
        };
    }

    private void setSteerNeutralMode(NeutralModeValue mode) {
        Arrays.stream(drivetrain.getModules()).forEach(module ->
                module.getSteerMotor().setNeutralMode(mode));

    }

    public void autoDrive(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
        Logger.recordOutput("Auto Speeds",
                ChassisSpeeds.fromRobotRelativeSpeeds(speeds, state.Pose.getRotation()));

        if (aimingMode != AimingMode.NO_AIM) {
            aimChassisAuto(speeds, feedforwards);
        } else {
            drivetrain.setControl(applyRobotSpeeds
                    .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                    .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                    .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage));
        }
    }

    public void drive(ChassisSpeeds speeds) {
        if (aimingMode != AimingMode.NO_AIM) {
            aimChassis(speeds);
        } else if (speeds.vxMetersPerSecond == 0 && speeds.vyMetersPerSecond == 0 && speeds.omegaRadiansPerSecond == 0) {
            resetAccelerationLimiters();
            setControl(brakeSwerve);
        } else {
            ChassisSpeeds limited = limitAcceleration(speeds);
            setControl(driveFieldCentric
                    .withVelocityX(limited.vxMetersPerSecond)
                    .withVelocityY(limited.vyMetersPerSecond)
                    .withRotationalRate(limited.omegaRadiansPerSecond)
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage));
        }
        Logger.recordOutput("Chassis/Aiming Target Heading", aimingTargetPose.getTranslation().minus(getPose().getTranslation()).getAngle());
    }

    private void resetAccelerationLimiters() {
        translationAccelerationLimiter.reset(Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond));
        rotationAccelerationLimiter.reset(getSpeeds().omegaRadiansPerSecond);
    }

    private void aimChassisAuto(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
        Logger.recordOutput("Chassis/Aiming Target Pose", aimingMode.getTargetPose());

        sotmAdjustedPose = calculateSOTMAdjustedPose(aimingMode == AimingMode.PASS_BOTTOM || aimingMode == AimingMode.PASS_TOP);
        aimingTargetAngle = sotmAdjustedPose.getTranslation().minus(aimingMode.getTargetPose().getTranslation()).getAngle();
        
        // Aim the chassis while passing only if we are aiming in passing mode.
        if (aimingMode != AimingMode.PASS_BOTTOM && aimingMode != AimingMode.PASS_TOP || isAimingInPassingMode) {
            speeds.omegaRadiansPerSecond = profiledPIDController.calculate(
                    state.Pose.getRotation().getRadians(),
                    aimingTargetAngle.getRadians());
        }

        setControl(applyRobotSpeeds
            .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
            .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
            .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
    }

    public void aimChassis(ChassisSpeeds speeds) {
        Logger.recordOutput("Chassis/Aiming Target Pose", aimingMode.getTargetPose());

        sotmAdjustedPose = calculateSOTMAdjustedPose(aimingMode == AimingMode.PASS_BOTTOM || aimingMode == AimingMode.PASS_TOP);
        aimingTargetAngle = aimingMode == AimingMode.HUB_BACKWARDS
                ? getPose().getTranslation().minus(aimingTargetPose.getTranslation()).getAngle()
                .rotateBy(Rotation2d.k180deg)
                :  sotmAdjustedPose.getTranslation().minus(aimingTargetPose.getTranslation()).getAngle();
        
        // Aim the chassis while passing only if we are aiming in passing mode.
        if (aimingMode != AimingMode.PASS_BOTTOM && aimingMode != AimingMode.PASS_TOP || isAimingInPassingMode) {
            speeds.omegaRadiansPerSecond = profiledPIDController.calculate(
                    state.Pose.getRotation().getRadians(),
                    aimingTargetAngle.getRadians());
        }

        // Limit maximum acceleration
        ChassisSpeeds limited = limitAcceleration(speeds);
        // Limit maximum speed during aiming
        LinearVelocity totalVel = MetersPerSecond.of(Math.sqrt(limited.vxMetersPerSecond * limited.vxMetersPerSecond + limited.vyMetersPerSecond * limited.vyMetersPerSecond));
        double scale = Math.min(MAX_AIMING_VELOCITY.in(MetersPerSecond) / totalVel.in(MetersPerSecond), 1);
        
        limited.vxMetersPerSecond *= scale;
        limited.vyMetersPerSecond *= scale;

        // Apply speeds
        setControl(driveFieldCentric
                .withVelocityX(limited.vxMetersPerSecond)
                .withVelocityY(limited.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond));
    }

    public void resetProfiledPIDController() {
        double currentHeading = getPose().getRotation().getRadians();
        double currentVelocity = getSpeeds().omegaRadiansPerSecond;
        profiledPIDController.reset(currentHeading, currentVelocity);
    }

    public void setAimingMode(AimingMode mode) {
        aimingMode = mode;
        aimingTargetPose = mode.getTargetPose();
        Logger.recordOutput("Chassis/Aiming Mode", mode.toString());
    }

    public void setUpHeadingPID() {
        SmartDashboard.putNumber("Chassis Heading kP", profiledPIDController.getP());
        SmartDashboard.putNumber("Chassis Heading kI", profiledPIDController.getI());
        SmartDashboard.putNumber("Chassis Heading kD", profiledPIDController.getD());

        SmartDashboard.putData("Apply Chassis Heading PID", Commands.runOnce(() -> {
            double kP = SmartDashboard.getNumber("Chassis Heading kP", 0);
            double kI = SmartDashboard.getNumber("Chassis Heading kI", 0);
            double kD = SmartDashboard.getNumber("Chassis Heading kD", 0);

            profiledPIDController.setPID(kP, kI, kD);
            org.tinylog.Logger.info("Applied chassis heading PID");
        }).withName("Apply Chassis Heading PID")
        .ignoringDisable(true));

        SmartDashboard.putNumber("Target Heading", 0);
        SmartDashboard.putData("Set Target Heading", Commands.run(() -> {
                    Angle targetHeading = Degrees.of(SmartDashboard.getNumber("Target Heading", 0));

                    double omegaRadiansPerSecond = profiledPIDController.calculate(
                            state.Pose.getRotation().getRadians(),
                            targetHeading.in(Radians));

                    setControl(driveFieldCentric
                            .withRotationalRate(omegaRadiansPerSecond));

                    Logger.recordOutput("Chassis/Target Heading", targetHeading.in(Degrees));
                    Logger.recordOutput("Chassis/Heading Error",
                            Math.abs(targetHeading.in(Degrees) - state.Pose.getRotation().getDegrees()));
                })
                .withName("Set Target Heading")
                .raceWith(Commands.waitUntil(new Trigger(() -> isAtShootingAngle()))).withName("Applied Target Heading")
                .andThen(() -> org.tinylog.Logger.info("Applied target heading")));
    }

    public void zeroHeading() {
        drivetrain.seedFieldCentric();
    }

    public void disableAimingInPassingMode() {
        isAimingInPassingMode = false;
    }

    public void enableAimingInPassingMode() {
        isAimingInPassingMode = true;
    }

    public boolean isAimingInPassingMode() {
        return isAimingInPassingMode;
    }

    public boolean isAtShootingAngle() {
        return profiledPIDController.atGoal();
    }

    public boolean isAiming() {
        return aimingMode != AimingMode.NO_AIM;
    }

    public Pose2d getAimingTargetPose() {
        return aimingTargetPose;
    }

    /**
     * Gets whether the chassis is stopped
     * @return true if the total chassis velocity is below the moving threshold
     */
    public boolean isStopped() {
        return getTotalVelocity().isNear(MetersPerSecond.of(0), MOVING_VELOCITY_THRESHOLD) && getAngularVelocity().isNear(RadiansPerSecond.of(0), MOVING_ANGULAR_VELOCITY_THRESHOLD);
    }

    /**
     * Gets the total velocity of the chassis
     * @return the total velocity of the chassis
     */
    public LinearVelocity getTotalVelocity() {
        ChassisSpeeds speeds = state.Speeds;

        // Calculate total velocity using the Pythagorean theorem
        LinearVelocity totalVelocity = MetersPerSecond.of(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond))   ;

        return totalVelocity;
    }

    public AngularVelocity getAngularVelocity() {
        return RadiansPerSecond.of(state.Speeds.omegaRadiansPerSecond);
    }

    private Angle[] getAndSetOffset(Angle[] newOffsets) {
        MagnetSensorConfigs cfg = new MagnetSensorConfigs();
        int moduleCount = drivetrain.getModules().length;
        Angle[] offsets = new Angle[moduleCount];
        for (var moduleNum = 0; moduleNum < moduleCount; moduleNum++) {
            var configurator = drivetrain.getModule(moduleNum).getEncoder().getConfigurator();
            // read current offset
            configurator.refresh(cfg);
            offsets[moduleNum] = cfg.getMagnetOffsetMeasure();
            // set new offset
            cfg.withMagnetOffset(newOffsets[moduleNum]);
            configurator.apply(cfg);

        }
        return offsets;
    }

    public void setSteerSlot0Configs(Slot0Configs cfg) {
        for (SwerveModule<TalonFX, TalonFX, CANcoder> module : drivetrain.getModules()) {
            module.getSteerMotor().getConfigurator().apply(cfg);
        }
    }

    // SysID

    private final SwerveRequest.SysIdSwerveTranslation sysIdTranslation = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains sysIdSteer = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation sysIdRotation = new SwerveRequest.SysIdSwerveRotation();


    private void driveVoltageControl(Voltage volts) {
        drivetrain.setControl(sysIdTranslation.withVolts(volts));
    }

    private void steerVoltageControl(Voltage volts) {
        drivetrain.setControl(sysIdSteer.withVolts(volts));
    }

    private void rotationControl(Voltage rotations) {
        drivetrain.setControl(sysIdRotation.withRotationalRate(rotations.in(Volts)));
        SignalLogger.writeDouble("Rotational Rate", rotations.in(Volts));
        SignalLogger.writeDouble("Pigeon Yaw", drivetrain.getPigeon2().getAccumGyroZ().getValue().in(Rotations));
        SignalLogger.writeDouble("Pigeon Yaw Velocity", drivetrain.getPigeon2().getAngularVelocityZWorld().getValue().in(RotationsPerSecond));
    }

    private SysIdRoutine createRotationSysID() {
        return new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        Seconds.of(10),
                        state -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        this::rotationControl,
                        null,
                        this));

    }

    private SysIdRoutine createSteerSysID() {
        return new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        Seconds.of(10),
                        state -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        this::steerVoltageControl,
                        null,
                        this));
    }

    private SysIdRoutine createDriveSysID() {
        return new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        Seconds.of(10),
                        state -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        this::driveVoltageControl,
                        null,
                        this));
    }

    public Pose2d getPose() {
        return state.Pose;
    }

    public Pose2d getSOTMAdjustedPose() {
        return sotmAdjustedPose;
    }

    private Pose2d calculateSOTMAdjustedPose(boolean isAimingAndPassing) {
        Pose2d pose = drivetrain.getState().Pose;

        ChassisSpeeds speeds = drivetrain.getState().Speeds;
        LinearVelocity totalVel = MetersPerSecond.of(Math.sqrt(speeds.vxMetersPerSecond * speeds.vxMetersPerSecond + speeds.vyMetersPerSecond * speeds.vyMetersPerSecond));

        // To avoid creating noise, don't apply the adjustment if the robot is moving very slowly
        if (totalVel.isNear(MetersPerSecond.zero(), MetersPerSecond.of(0.25))) {
            return pose;
        }

        // Use ds = v*dt (first order position prediction)
        Time tof = isAimingAndPassing ? ShooterConstants.PASS_TOF : ShooterConstants.SHOOT_TOF;
        Distance dx = MetersPerSecond.of(speeds.vxMetersPerSecond).times(tof); // v * dt
        Distance dy = MetersPerSecond.of(speeds.vyMetersPerSecond).times(tof); // v * dt

        return pose.plus(new Transform2d(dx, dy, Rotation2d.fromDegrees(0)));
    }

    public ChassisSpeeds getSpeeds() {
        return state.Speeds;
    }

    @Override
    public void close() {
        drivetrain.close();
    }

    public void addVisionPositionMeasurement(Pose2d pose, double timestampSeconds, Vector<N3> stdDevs) {
        drivetrain.setVisionMeasurementStdDevs(stdDevs);
        // Time in Networktables (where the position estimation time comes from) is recorded in FPGA time,
        // while the CTRE Swerve pose estimator uses current time, so we have to convert to current time here.
        // See https://www.chiefdelphi.com/t/ctre-swerve-addvisionmeasurment-having-no-effect/482024/5
        drivetrain.addVisionMeasurement(pose, Utils.fpgaToCurrentTime(timestampSeconds));
    }

    public Rotation2d getChassisHeading() {
        return state.Pose.getRotation();
    }

    public void setControl(SwerveRequest request) {
        drivetrain.setControl(request);
    }

    enum AimingMode {
        NO_AIM(new Pose2d(), new Pose2d()),
        HUB(FieldConstants.BLUE_HUB_POSE, FieldConstants.RED_HUB_POSE),
        PASS_BOTTOM(FieldConstants.BLUE_OUTPOST_PASSING_POSE, FieldConstants.RED_OUTPOST_PASSING_POSE),
        PASS_TOP(FieldConstants.BLUE_DEPOT_PASSING_POSE, FieldConstants.RED_DEPOT_PASSING_POSE),
        HUB_BACKWARDS(FieldConstants.BLUE_HUB_POSE, FieldConstants.RED_HUB_POSE);

        private final Pose2d bluePose;
        private final Pose2d redPose;

        AimingMode(Pose2d bluePose, Pose2d redPose) {
            this.bluePose = bluePose;
            this.redPose = redPose;
        }

        public Pose2d getTargetPose() {
            if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
                return redPose;
            } else {
                return bluePose;
            }
        }
    }

    @Override
    public Current getTotalCurrent() {
        Current totalCurrent = Amps.of(0);
        for (SwerveModule<TalonFX, TalonFX, CANcoder> module : drivetrain.getModules()) {
            totalCurrent = totalCurrent.plus(module.getDriveMotor().getSupplyCurrent().getValue().plus(module.getSteerMotor().getSupplyCurrent().getValue()));
        }
        return totalCurrent;
    }


    public void setSupplyCurrentLimitEnabled(boolean enabled) {
        for (SwerveModule<TalonFX, TalonFX, CANcoder> module : drivetrain.getModules()) {
            CurrentLimitsConfigs lowerCurrentLimitsConfigDrive = new CurrentLimitsConfigs();
            CurrentLimitsConfigs lowerCurrentLimitsConfigSteer = new CurrentLimitsConfigs();
            TalonFX driveMotor = module.getDriveMotor();
            TalonFX steerMotor = module.getSteerMotor();

            // Refresh (get the old configs) and modify the current limit configs
            driveMotor.getConfigurator().refresh(lowerCurrentLimitsConfigDrive);

            steerMotor.getConfigurator().refresh(lowerCurrentLimitsConfigSteer);

            // Apply current limit configs
            driveMotor.getConfigurator().apply(lowerCurrentLimitsConfigDrive
                    .withSupplyCurrentLimit(enabled ? 
                        ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT 
                        : ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT_AUTO)
                    .withSupplyCurrentLowerLimit(enabled ? 
                        ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT 
                        : ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT_AUTO));

            steerMotor.getConfigurator().apply(lowerCurrentLimitsConfigSteer
                    .withSupplyCurrentLimit(enabled ? ChassisConstants.STEER_SUPPLY_CURRENT_LIMIT : ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT_AUTO)
                    .withSupplyCurrentLowerLimit(enabled ? ChassisConstants.STEER_SUPPLY_CURRENT_LIMIT : ChassisConstants.DRIVE_SUPPLY_CURRENT_LIMIT_AUTO));
        }

        org.tinylog.Logger.info("Set chassis supply current limit enabled: " + enabled);
        Logger.recordOutput("Chassis/Current Limit Enabled", enabled);
    }

    public Trigger createTrenchProtectionTrigger() {
        Trigger protectedTrigger = new Trigger(() -> {
            Translation2d robotPos = getPose().getTranslation();
            double speedMagnitude = Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond);

            double expand = 0.0;
            if (speedMagnitude > FieldConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD) {
                expand = (speedMagnitude - FieldConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD)
                        * FieldConstants.TRENCH_EXPAND_SCALE;
            }

            return FieldConstants.BLUE_LEFT_TRENCH.expand(expand).contains(robotPos) ||
                    FieldConstants.BLUE_RIGHT_TRENCH.expand(expand).contains(robotPos) ||
                    FieldConstants.RED_LEFT_TRENCH.expand(expand).contains(robotPos) ||
                    FieldConstants.RED_RIGHT_TRENCH.expand(expand).contains(robotPos);
        });
        return protectedTrigger;
    }


    public void logTrenchRegions() {
        double speedMagnitude = Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond);
        double expand = 0.0;
        if (speedMagnitude > FieldConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD) {
            expand = (speedMagnitude - FieldConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD)
                    * FieldConstants.TRENCH_EXPAND_SCALE;
        }

        Logger.recordOutput("Chassis/Regions/BlueLeftTrench", rectangleToPoses(FieldConstants.BLUE_LEFT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/BlueRightTrench", rectangleToPoses(FieldConstants.BLUE_RIGHT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/RedLeftTrench", rectangleToPoses(FieldConstants.RED_LEFT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/RedRightTrench", rectangleToPoses(FieldConstants.RED_RIGHT_TRENCH.expand(expand)));
    }

    private Pose2d[] rectangleToPoses(FieldConstants.RectangleWithCorners rect) {
        double minX = Math.min(rect.ll().getX(), rect.ur().getX());
        double minY = Math.min(rect.ll().getY(), rect.ur().getY());
        double maxX = Math.max(rect.ll().getX(), rect.ur().getX());
        double maxY = Math.max(rect.ll().getY(), rect.ur().getY());
        return new Pose2d[]{
                new Pose2d(minX, minY, Rotation2d.kZero),
                new Pose2d(maxX, minY, Rotation2d.kZero),
                new Pose2d(maxX, maxY, Rotation2d.kZero),
                new Pose2d(minX, maxY, Rotation2d.kZero),
                new Pose2d(minX, minY, Rotation2d.kZero)
        };
    }
}
