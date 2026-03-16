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

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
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
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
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

import static edu.wpi.first.units.Units.*;

public final class ChassisSubsystem extends AbstractSubsystem implements AutoCloseable {

    private Angle[] oldOffsets;
    private final static Angle[] ZERO_OFFSETS = new Angle[] {
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0)
    };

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

    private final SlewRateLimiter translationXAccelerationLimiter;
    private final SlewRateLimiter translationYAccelerationLimiter;
    private final SlewRateLimiter rotationAccelerationLimiter;

    private final ChassisSpeeds lastSpeeds = new ChassisSpeeds();

    private final ProfiledPIDController profiledPIDController;

    private SwerveDriveState state;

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
        aimingTargetAngle = aimingTargetPose.getTranslation().minus(getPose().getTranslation()).getAngle().rotateBy(getOperatorPerspectiveForward());

        simulation = Robot.isSimulation() ? new ChassisSimulation(drivetrain.getPigeon2(), drivetrain.getModules(), this::resetPose) : null;

        registerSysIdRoutine("Chassis Drive", createDriveSysID());
        registerSysIdRoutine("Chassis Steer", createSteerSysID());

        registerSysIdRoutine("Chassis Rotation", createRotationSysID());
        translationXAccelerationLimiter = new SlewRateLimiter(
                MAX_ACCELERATION.in(MetersPerSecondPerSecond), MAX_DECELERATION.in(MetersPerSecondPerSecond),getSpeeds().vxMetersPerSecond);
        translationYAccelerationLimiter = new SlewRateLimiter(
                MAX_ACCELERATION.in(MetersPerSecondPerSecond), MAX_DECELERATION.in(MetersPerSecondPerSecond),getSpeeds().vyMetersPerSecond);
        rotationAccelerationLimiter = new SlewRateLimiter(
                MAX_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond), MAX_ANGULAR_DECELERATION.in(RadiansPerSecondPerSecond),getSpeeds().omegaRadiansPerSecond);
        profiledPIDController = new ProfiledPIDController(HEADING_CONTROL_KP, HEADING_CONTROL_KI, HEADING_CONTROL_KD, CONSTRAINTS);
        profiledPIDController.enableContinuousInput(-Math.PI, Math.PI);

        setUpHeadingPID();

        registerSystemCheckRoutine("Chassis Drive",
                () -> Commands.run(() -> drive(new ChassisSpeeds(
                        MetersPerSecond.of(0), MetersPerSecond.of(0), RotationsPerSecond.of(3d))))
                        .withTimeout(5)
                        .finallyDo(() -> drivetrain.setControl(new SwerveRequest.Idle())),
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
                        .withTimeout(5)
                        .finallyDo(() -> drivetrain.setControl(new SwerveRequest.Idle())),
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

        // SmartDashboard.putNumber("Steer kP", 0);
        // SmartDashboard.putNumber("Steer kI", 0);
        // SmartDashboard.putNumber("Steer kD", 0);
        // SmartDashboard.putNumber("Steer kS", 0);
        // SmartDashboard.putNumber("Steer kV", 0);
        // SmartDashboard.putNumber("Steer kA", 0);
        // SmartDashboard.putData("Apply Steer PID", Commands.runOnce(
        // () -> {
        // Slot0Configs cfg = new Slot0Configs();
        // cfg.kP = SmartDashboard.getNumber("Steer kP", 0);
        // cfg.kI = SmartDashboard.getNumber("Steer kI", 0);
        // cfg.kD = SmartDashboard.getNumber("Steer kD", 0);
        // cfg.kS = SmartDashboard.getNumber("Steer kS", 0);
        // cfg.kV = SmartDashboard.getNumber("Steer kV", 0);
        // cfg.kA = SmartDashboard.getNumber("Steer kA", 0);
        // setSteerSlot0Configs(cfg);
        // }
        // ).ignoringDisable(true));





    }

    public Rotation2d getOperatorPerspectiveForward() {
        return drivetrain.getOperatorForwardDirection();
    }

    private ChassisSpeeds limitAcceleration(ChassisSpeeds speeds) {
        double limitedTranslationXSpeed = translationXAccelerationLimiter.calculate(speeds.vxMetersPerSecond);
        double limitedTranslationYSpeed = translationYAccelerationLimiter.calculate(speeds.vyMetersPerSecond);
        double limitedRotationSpeed = rotationAccelerationLimiter.calculate(speeds.omegaRadiansPerSecond);
        return new ChassisSpeeds(limitedTranslationXSpeed, limitedTranslationYSpeed,
                limitedRotationSpeed);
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

        Logger.recordOutput("BatteryVoltage", RobotController.getBatteryVoltage());

        Logger.recordOutput("Drive/OdometryPose", state.Pose);
        Logger.recordOutput("Drive/PoseAfterTOF", sotmAdjustedPose);
        Logger.recordOutput("Drive/TargetStates", state.ModuleTargets);
        Logger.recordOutput("Drive/MeasuredStates", state.ModuleStates);
        Logger.recordOutput("Drive/MeasuredSpeeds", state.Speeds);

        Logger.recordOutput("Drive/Drive SupplyCurrent/FL", drivetrain.getModule(0).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Drive SupplyCurrent/FR", drivetrain.getModule(1).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Drive SupplyCurrent/BL", drivetrain.getModule(2).getDriveMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Drive SupplyCurrent/BR", drivetrain.getModule(3).getDriveMotor().getSupplyCurrent().getValue());

        Logger.recordOutput("Drive/Steer SupplyCurrent/FL", drivetrain.getModule(0).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Steer SupplyCurrent/FR", drivetrain.getModule(1).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Steer SupplyCurrent/BL", drivetrain.getModule(2).getSteerMotor().getSupplyCurrent().getValue());
        Logger.recordOutput("Drive/Steer SupplyCurrent/BR", drivetrain.getModule(3).getSteerMotor().getSupplyCurrent().getValue());

        Logger.recordOutput("Chassis/Chassis Heading", state.Pose.getRotation().getDegrees());
        Logger.recordOutput("Chassis/Target Shooting Angle", aimingTargetAngle.getDegrees());
        Logger.recordOutput("Chassis/Is At Shooting Angle", isAtShootingAngle());

        double aimingHeadingError = Math.abs(aimingTargetAngle.minus(drivetrain.getStateCopy().Pose.getRotation()).getDegrees());
        Logger.recordOutput("Chassis/Aiming Heading Error", aimingHeadingError);

        // Log trench protection regions
        logTrenchRegions();

        // Update last speeds for acceleration tracking
        lastSpeeds.vxMetersPerSecond = state.Speeds.vxMetersPerSecond;
        lastSpeeds.vyMetersPerSecond = state.Speeds.vyMetersPerSecond;
        lastSpeeds.omegaRadiansPerSecond = state.Speeds.omegaRadiansPerSecond;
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
                ChassisSpeeds.fromRobotRelativeSpeeds(speeds, drivetrain.getState().Pose.getRotation()));

        if (aimingMode != AimingMode.NO_AIM) {
            aimChassis(speeds);
        }
        else {
            drivetrain.setControl(applyRobotSpeeds
                .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
        }
    }

    public void drive(ChassisSpeeds speeds) {
        if (aimingMode != AimingMode.NO_AIM) {
            aimChassis(speeds);
        }
        else if (speeds.vxMetersPerSecond == 0 && speeds.vyMetersPerSecond == 0 && speeds.omegaRadiansPerSecond == 0) {
            translationXAccelerationLimiter.reset(getSpeeds().vxMetersPerSecond);
            translationYAccelerationLimiter.reset(getSpeeds().vyMetersPerSecond);
            rotationAccelerationLimiter.reset(getSpeeds().omegaRadiansPerSecond);
            setControl(brakeSwerve);
        }
        else {
            ChassisSpeeds limited = limitAcceleration(speeds);
            setControl(driveFieldCentric
                    .withVelocityX(limited.vxMetersPerSecond)
                    .withVelocityY(limited.vyMetersPerSecond)
                    .withRotationalRate(limited.omegaRadiansPerSecond));
        }
        Logger.recordOutput("Chassis", aimingTargetPose.getTranslation().minus(getPose().getTranslation()).getAngle());
    }

    public void aimChassis(ChassisSpeeds speeds) {
        sotmAdjustedPose = calculateSOTMAdjustedPose(speeds);
        aimingTargetAngle = sotmAdjustedPose.getTranslation().minus(aimingTargetPose.getTranslation()).getAngle();

        speeds.omegaRadiansPerSecond = profiledPIDController.calculate(
            state.Pose.getRotation().getRadians(),
            aimingTargetAngle.getRadians());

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
        Logger.recordOutput("Drive/Aiming Mode", mode.toString());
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
        }).ignoringDisable(true));

        SmartDashboard.putNumber("Target Heading", 0);
        SmartDashboard.putData("Set Target Heading", Commands.run(() -> {
            Angle targetHeading = Degrees.of(SmartDashboard.getNumber("Target Heading", 0));

            double omegaRadiansPerSecond = profiledPIDController.calculate(
                drivetrain.getStateCopy().Pose.getRotation().getRadians(),
                targetHeading.in(Radians));

            setControl(driveFieldCentric
                .withRotationalRate(omegaRadiansPerSecond));

            Logger.recordOutput("Chassis/Target Heading", targetHeading.in(Degrees));
            Logger.recordOutput("Chassis/Heading Error",
                Math.abs(targetHeading.in(Degrees) - drivetrain.getStateCopy().Pose.getRotation().getDegrees()));
        })
        .raceWith(Commands.waitUntil(new Trigger(() -> isAtShootingAngle())))
        .andThen(() -> org.tinylog.Logger.info("Applied target heading")));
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

    private void rotationControl(Voltage rotations){
        drivetrain.setControl(sysIdRotation.withRotationalRate(rotations.in(Volts)));
        SignalLogger.writeDouble("Rotational Rate", rotations.in(Volts));

    }

    private SysIdRoutine createRotationSysID(){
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

    private Pose2d calculateSOTMAdjustedPose(ChassisSpeeds requestedSpeeds) {
        ChassisSpeeds currentSpeeds = getSpeeds();
        Time dt = Seconds.of(0.02); // Assuming standard 50Hz TimedRobot loop

        // 1. Measured acceleration (what the robot physically did over the last 20ms)
        LinearAcceleration measuredAccelX = MetersPerSecond.of(currentSpeeds.vxMetersPerSecond).minus(MetersPerSecond.of(lastSpeeds.vxMetersPerSecond)).div(dt);
        LinearAcceleration measuredAccelY = MetersPerSecond.of(currentSpeeds.vyMetersPerSecond).minus(MetersPerSecond.of(lastSpeeds.vyMetersPerSecond)).div(dt);

        // // 2. Requested acceleration (what the inputs are asking the robot to do next)
        // LinearAcceleration requestedAccelX = MetersPerSecond.of(requestedSpeeds.vxMetersPerSecond).minus(MetersPerSecond.of(currentSpeeds.vxMetersPerSecond)).div(dt);
        // LinearAcceleration requestedAccelY = MetersPerSecond.of(requestedSpeeds.vyMetersPerSecond).minus(MetersPerSecond.of(currentSpeeds.vyMetersPerSecond)).div(dt);

        // // Average them to predict acceleration during the time of flight
        // // This balances actual physical momentum with future driver intent
        // LinearAcceleration accelX = measuredAccelX.plus(requestedAccelX).div(2.0);
        // LinearAcceleration accelY = measuredAccelY.plus(requestedAccelY).div(2.0);

        return calculateSOTMAdjustedPose(measuredAccelX, measuredAccelY);
    }    
    
    public Pose2d getPose() {
        return drivetrain.getState().Pose;
    }

    public Pose2d getSOTMAdjustedPose() {
        return sotmAdjustedPose;
    }

    private Pose2d calculateSOTMAdjustedPose(LinearAcceleration accelerationX, LinearAcceleration accelerationY) {
        Pose2d pose = drivetrain.getState().Pose;

        ChassisSpeeds speeds = drivetrain.getState().Speeds;
        LinearVelocity totalVel = MetersPerSecond.of(Math.sqrt(speeds.vxMetersPerSecond * speeds.vxMetersPerSecond + speeds.vyMetersPerSecond * speeds.vyMetersPerSecond));

        // To avoid creating noise, don't apply the adjustment if the robot is moving very slowly
        if (totalVel.isNear(MetersPerSecond.zero(), MetersPerSecond.of(0.3))) {
            return pose;
        }

        // Use ds = v*dt + 0.5*a*dt^2 (second order position prediction)
        Distance dx = MetersPerSecond.of(speeds.vxMetersPerSecond).times(ShooterConstants.SHOOT_TOF) // v * dt
            .plus(accelerationX.times(ShooterConstants.SHOOT_TOF).times(ShooterConstants.SHOOT_TOF).div(2)); // 0.5 * a * dt^2
        Distance dy = MetersPerSecond.of(speeds.vyMetersPerSecond).times(ShooterConstants.SHOOT_TOF) // v * dt
            .plus(accelerationY.times(ShooterConstants.SHOOT_TOF).times(ShooterConstants.SHOOT_TOF).div(2)); // 0.5 * a * dt^2
        return pose.plus(new Transform2d(dx, dy, Rotation2d.fromDegrees(0)));
    }

    public ChassisSpeeds getSpeeds() {
        return drivetrain.getState().Speeds;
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
        NO_AIM(new Pose2d()),
        HUB(FieldConstants.BLUE_HUB_POSE);
        
        private Pose2d bluePose;

        AimingMode(Pose2d bluePose) {
            this.bluePose = bluePose;
        }

        public Pose2d getTargetPose() {
            if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
                return FlippingUtil.flipFieldPose(bluePose);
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


    public Trigger createTrenchProtectionTrigger() {
        Trigger protectedTrigger = new Trigger(() -> {
            Translation2d robotPos = getPose().getTranslation();
            double speedMagnitude = Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond);

            double expand = 0.0;
            if (speedMagnitude > ShooterConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD) {
                expand = (speedMagnitude - ShooterConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD)
                        * ShooterConstants.TRENCH_EXPAND_SCALE;
            }

            return ShooterConstants.BLUE_LEFT_TRENCH.expand(expand).contains(robotPos) ||
                    ShooterConstants.BLUE_RIGHT_TRENCH.expand(expand).contains(robotPos) ||
                    ShooterConstants.RED_LEFT_TRENCH.expand(expand).contains(robotPos) ||
                    ShooterConstants.RED_RIGHT_TRENCH.expand(expand).contains(robotPos);
        });
        return protectedTrigger;
    }


    public void logTrenchRegions() {
        double speedMagnitude = Math.hypot(getSpeeds().vxMetersPerSecond, getSpeeds().vyMetersPerSecond);
        double expand = 0.0;
        if (speedMagnitude > ShooterConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD) {
            expand = (speedMagnitude - ShooterConstants.TRENCH_EXPAND_VELOCITY_THRESHOLD)
                     * ShooterConstants.TRENCH_EXPAND_SCALE;
        }

        Logger.recordOutput("Chassis/Regions/BlueLeftTrench", rectangleToPoses(ShooterConstants.BLUE_LEFT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/BlueRightTrench", rectangleToPoses(ShooterConstants.BLUE_RIGHT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/RedLeftTrench", rectangleToPoses(ShooterConstants.RED_LEFT_TRENCH.expand(expand)));
        Logger.recordOutput("Chassis/Regions/RedRightTrench", rectangleToPoses(ShooterConstants.RED_RIGHT_TRENCH.expand(expand)));
    }

    private Pose2d[] rectangleToPoses(ShooterConstants.RectangleWithCorners rect) {
        double minX = Math.min(rect.ll().getX(), rect.ur().getX());
        double minY = Math.min(rect.ll().getY(), rect.ur().getY());
        double maxX = Math.max(rect.ll().getX(), rect.ur().getX());
        double maxY = Math.max(rect.ll().getY(), rect.ur().getY());
        return new Pose2d[] {
            new Pose2d(minX, minY, Rotation2d.kZero),
            new Pose2d(maxX, minY, Rotation2d.kZero),
            new Pose2d(maxX, maxY, Rotation2d.kZero),
            new Pose2d(minX, maxY, Rotation2d.kZero),
            new Pose2d(minX, minY, Rotation2d.kZero)
        };
    }
}
