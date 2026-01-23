/*
 * MIT License
 *
 * Copyright (c) 2025 Bear Metal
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
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.utility.WheelForceCalculator.Feedforwards;
import com.pathplanner.lib.util.DriveFeedforwards;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static org.tahomarobotics.robot.RobotMap.*;

import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.RobotMap.ModuleId;

import static edu.wpi.first.units.Units.*;

public class ChassisSubsystem extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Subsystem {

    private static final ModuleId[] MODULE_IDS = new ModuleId[] {
            FRONT_LEFT_MODULE,
            FRONT_RIGHT_MODULE,
            BACK_LEFT_MODULE,
            BACK_RIGHT_MODULE
    };

    private final ChassisSimulation simulation;
    private boolean isOperatorPerspectiveApplied;
    private final SwerveRequest.ApplyRobotSpeeds applyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();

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
        super(driveMotorConstructor, steerMotorConstructor, encoderConstructor, drivetrainConstants, modules);



        simulation = Robot.isSimulation() ? new ChassisSimulation(getPigeon2(), getModules()) : null;
        // SmartDashboard.putNumber("Steer kP", 0);
        // SmartDashboard.putNumber("Steer kI", 0);
        // SmartDashboard.putNumber("Steer kD", 0);
        // SmartDashboard.putNumber("Steer kS", 0);
        // SmartDashboard.putNumber("Steer kV", 0);
        // SmartDashboard.putNumber("Steer kA", 0);
        // SmartDashboard.putData("Apply Steer PID", Commands.runOnce(
        //     () -> {
        //         Slot0Configs cfg = new Slot0Configs();
        //         cfg.kP = SmartDashboard.getNumber("Steer kP", 0);
        //         cfg.kI = SmartDashboard.getNumber("Steer kI", 0);
        //         cfg.kD = SmartDashboard.getNumber("Steer kD", 0);
        //         cfg.kS = SmartDashboard.getNumber("Steer kS", 0);
        //         cfg.kV = SmartDashboard.getNumber("Steer kV", 0);
        //         cfg.kA = SmartDashboard.getNumber("Steer kA", 0);
        //         setSteerSlot0Configs(cfg);
        //     }
        // ).ignoringDisable(true));
    }

    @Override
    public void periodic() {
        if (!isOperatorPerspectiveApplied || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(allianceColor -> {
                setOperatorPerspectiveForward(allianceColor == Alliance.Red ? Rotation2d.k180deg : Rotation2d.kZero);
                isOperatorPerspectiveApplied = true;
            });
        }

        Logger.recordOutput("BatteryVoltage", RobotController.getBatteryVoltage());
        var state = getStateCopy();
        Logger.recordOutput("Drive/OdometryPose", state.Pose);
        Logger.recordOutput("Drive/TargetStates", state.ModuleTargets);
        Logger.recordOutput("Drive/MeasuredStates", state.ModuleStates);
        Logger.recordOutput("Drive/MeasuredSpeeds", state.Speeds);
    }

    public ChassisSimulation getSimulation() {
        return simulation;
    }

    /**
     * Resets the robot pose along with simulated pose
     */
    public void resetPose(Pose2d pose) {
        super.resetPose(pose);


        if (Robot.isSimulation()) {
            simulation.setPose(pose);
        }
    }

    /* Used to prevent PathPlanner resetting our pose when we start a path.
     * Instead, we reset our pose when the path is selected and then use vision 
     * to find our real pose.
     */
    public void dummy(Pose2d pose) {}

    Angle[] oldOffsets = new Angle[getModules().length];
    private final static Angle[] ZERO_OFFSETS = new Angle[] {
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0),
            Degrees.of(0.0)
    };

    public void initAlign() {
        coast();
        oldOffsets = getAndSetOffset(ZERO_OFFSETS);

        System.out.println("Aligning Swerve Modules");
        org.tinylog.Logger.info("Aligning Swerve Modules");
    }

    private void cancelAlign() {
        brake();
        for (var moduleNum = 0; moduleNum < getModules().length; moduleNum++) {
            getAndSetOffset(oldOffsets);
        }
        org.tinylog.Logger.info("Cancelling Swerve Module ReAlignment");
        System.out.println("Align Cancelled");
        /*
         * Restore offsets
         * Reset coast
         */
    }

    private void completeAlign() {
        /*
         * Get current angles and negate as new offsets
         * Save new offsets in preferences
         * Apply new offsets
         * Reset coast
         */
        brake();
        Angle[] newOffsets = new Angle[getModules().length];
        for (var moduleNum = 0; moduleNum < getModules().length; moduleNum++) {
            newOffsets[moduleNum] = getModule(moduleNum).getCurrentState().angle.getMeasure().unaryMinus();
            Preferences.setDouble(ChassisConstants.getModuleOffKey(MODULE_IDS[moduleNum]),
                    newOffsets[moduleNum].in(Degrees));
        }
        getAndSetOffset(newOffsets);
        org.tinylog.Logger.info("Swerve Modules Aligned");
        System.out.println("Swerve Modules Aligned");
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

    public void coast() {
        for (var module = 0; module < getModules().length; module++) {
            getModule(module).getSteerMotor().setNeutralMode(NeutralModeValue.Coast);
        }
    }

    public void brake() {
        for (var module = 0; module < getModules().length; module++) {
            getModule(module).getSteerMotor().setNeutralMode(NeutralModeValue.Brake);
        }
    }

    public void autoDrive(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
        org.littletonrobotics.junction.Logger.recordOutput("Auto Speeds", ChassisSpeeds.fromRobotRelativeSpeeds(speeds, getState().Pose.getRotation()));
            setControl(applyRobotSpeeds
                    .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                    .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                    .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
    }

    public Angle[] getAndSetOffset(Angle[] newOffsets) {
        MagnetSensorConfigs cfg = new MagnetSensorConfigs();
        int moduleCount = getModules().length;
        Angle[] offsets = new Angle[moduleCount];
        for (var moduleNum = 0; moduleNum < moduleCount; moduleNum++) {
            var configurator = getModule(moduleNum).getEncoder().getConfigurator();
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
        for (SwerveModule<TalonFX, TalonFX, CANcoder> module : getModules()) {
            module.getSteerMotor().getConfigurator().apply(cfg);
        }
    }

    // SysID

    private final SwerveRequest.SysIdSwerveTranslation sysIdTranslation = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains sysIdSteer = new SwerveRequest.SysIdSwerveSteerGains();

    private void driveVoltageControl(Voltage volts) {
        setControl(sysIdTranslation.withVolts(volts));
    }

    private void steerVoltageControl(Voltage volts) {
        setControl(sysIdSteer.withVolts(volts));
    }

    public SysIdRoutine steerSysID = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(1).per(Second), 
            Volts.of(4), 
            Seconds.of(10),
            state -> SignalLogger.writeString("state", state.toString())), 
        new SysIdRoutine.Mechanism(
            this::steerVoltageControl,
            null,
            this)
    );

    public SysIdRoutine driveSysID = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(1).per(Second), 
            Volts.of(4), 
            Seconds.of(10),
            state -> SignalLogger.writeString("state", state.toString())), 
        new SysIdRoutine.Mechanism(
            this::driveVoltageControl,
            null,
            this)
    );
    public Pose2d getPose() {
        return getState().Pose;
    }

    public ChassisSpeeds getSpeeds() {
        return getState().Speeds;
}




    // modules encoder config refresh
    //
    //
    // public void newOffsets() {
    // for (var module : getModules()) {
    // Preferences.setDouble(module+ "Offset",
    // module.getCurrentState().angle.getDegrees() * -1);
    //
    // }
}
