// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.ckrobotics.robot;


import org.ckrobotics.robot.constants.Constants;
import org.ckrobotics.robot.config.RobotIdentity;
import org.ckrobotics.robot.subsystems.Superstructure;
import org.ckrobotics.robot.subsystems.climb_template.ClimbSubsystem;
import org.ckrobotics.robot.subsystems.climb_template.climb.ClimbIOTalonFX;
import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystem;
import org.ckrobotics.robot.subsystems.intake_template.extension.ExtensionIOTalonFX;
import org.ckrobotics.robot.subsystems.intake_template.intake.IntakeIOTalonFX;
import org.ckrobotics.robot.subsystems.led.LEDIOCANdle;
import org.ckrobotics.robot.subsystems.led.LEDSubsystem;
import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystem;
import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConstants;
import org.ckrobotics.robot.subsystems.shooter_template.indexer.IndexerIOTalonFX;
import org.ckrobotics.robot.subsystems.shooter_template.shooter.ShooterIOTalonFX;
// import org.ckrobotics.robot.subsystems.shooter_template.spindexer.SpindexerIOTalonFX;
import org.ckrobotics.robot.util.OperatorDashboard;
import org.unicore.lib.swerve.SwerveIOCTRE;
import org.unicore.lib.swerve.SwerveSubsystem;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.geometry.Geometry.Odometry3dStamped;
import org.unicore.lib.util.toggles.TogglesIOHardware;
import org.unicore.lib.vision.VisionIO;
import org.unicore.lib.vision.VisionIOLimelight;
import org.unicore.lib.vision.VisionIOPhotonVision;
import org.unicore.lib.vision.VisionSubsystem;
import org.unicore.lib.vision.VisionSubsystemConfig;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
    private final String paramFileName;
    private static final String SHOOTER_CAMERA_NAME = "limelight-shooter";

    private final SwerveSubsystem swerveSubsystem;
    private final VisionSubsystem visionSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final ShooterSubsystem shooterSubsystem;
    private final LEDSubsystem ledSubsystem;
    private final ClimbSubsystem climbSubsystem;
    private final OperatorDashboard operatorDashboard;

    private final Superstructure superstructure; // = new Superstructure();

    private final CommandXboxController driver = new CommandXboxController(0);
    private final CommandXboxController operator = new CommandXboxController(1);

    public RobotContainer() {
        paramFileName = RobotIdentity.getIdentity().name();

        var swerveIO = new SwerveIOCTRE(paramFileName);
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>[] moduleConstants =
                swerveIO.getModuleConstants();

        swerveSubsystem = new SwerveSubsystem(
                swerveIO,
                driver,
                moduleConstants[0].SpeedAt12Volts,
                moduleConstants[0].SpeedAt12Volts
                        / Math.hypot(moduleConstants[0].LocationX, moduleConstants[0].LocationY));

        intakeSubsystem = new IntakeSubsystem(
                new IntakeIOTalonFX(paramFileName), new ExtensionIOTalonFX(paramFileName));

        // shooterSubsystem = new ShooterSubsystem(new SpindexerIOTalonFX(paramFileName),
        //                                         new IndexerIOTalonFX(paramFileName),
        //                                         new ShooterIOTalonFX(paramFileName),
        //                                         swerveSubsystem::getPose,
        //                                         swerveSubsystem::getChassisSpeeds);

        shooterSubsystem = new ShooterSubsystem(new IndexerIOTalonFX(paramFileName),
                                                new ShooterIOTalonFX(paramFileName),
                                                swerveSubsystem::getPose,
                                                swerveSubsystem::getChassisSpeeds);

        climbSubsystem = new ClimbSubsystem(new ClimbIOTalonFX(paramFileName));

        var visionIOConfigs = new ParamsLoader<>(paramFileName, VisionSubsystemConfig.class)
                            .getConfig().getVisionConfig().getVisionIOConfigs();
        VisionIO[] visionIOs = new VisionIO[visionIOConfigs.size()];

        for (int i = 0; i < visionIOs.length; i++) {
            switch (visionIOConfigs.get(i).getCameraType()) {
                case PHOTON_VISION:
                    /** 
                    * We initialize as VisionIOPhotonVision (specific type) rather than VisionIO (generic)
                    * so we can access turret-specific registration methods not present in the base interface.
                    */
                    VisionIOPhotonVision photonIO = new VisionIOPhotonVision(paramFileName, visionIOConfigs.get(i).getName(),
                                                            swerveSubsystem::getOdometry3dStamped,
                                                            swerveSubsystem::getLastUsedMeasurementTimestamp);
                    visionIOs[i] = photonIO;
                    if (visionIOConfigs.get(i).getName().equals(SHOOTER_CAMERA_NAME)) {
                        final VisionIO currentVisionIO = visionIOs[i];
                        var lengthOffsetMeters = new LoggedNetworkNumber("/Tuning/lengthOffsetMeters", photonIO.getCameraToRobotCenter().getX()); 
                        var widthOffsetMeters = new LoggedNetworkNumber("/Tuning/widthOffsetMeters", photonIO.getCameraToRobotCenter().getY());
                        var heightOffsetMeters = new LoggedNetworkNumber("/Tuning/heightOffsetMeters", photonIO.getCameraToRobotCenter().getZ());
                        var rot = photonIO.getCameraToRobotCenter().getRotation();
                        photonIO.registerTransform3dWithTwistToRobotCenterSupplier(
                            () -> {
                                Transform3d cameraPoseShooterBaseRelative =
                                        new Transform3d(ShooterSubsystemConstants.SHOOTER_BASE_HOME_POSE.getTranslation(), ShooterSubsystemConstants.SHOOTER_BASE_HOME_POSE.getRotation())
                                                .inverse().plus(new Transform3d(new Translation3d(lengthOffsetMeters.get(), widthOffsetMeters.get(), heightOffsetMeters.get()), rot));
                                Pose3d cameraPoseRobotRelative = shooterSubsystem.getShooterBasePose3d().plus(cameraPoseShooterBaseRelative);
                                return new Odometry3dStamped(Timer.getFPGATimestamp(), cameraPoseRobotRelative, shooterSubsystem.getShooterBaseTwist3d());
                            }
                        );
                    }
                    break;
                case LIMELIGHT:
                    VisionIOLimelight limelightIO = new VisionIOLimelight(paramFileName, visionIOConfigs.get(i).getName(),
                                                                         swerveSubsystem::getOdometry3dStamped,
                                                                         swerveSubsystem::getLastUsedMeasurementTimestamp);
                    visionIOs[i] = limelightIO;
                    if (visionIOConfigs.get(i).getName().equals(SHOOTER_CAMERA_NAME)) {
                        final VisionIO currentVisionIO = visionIOs[i];
                        var lengthOffsetMeters = new LoggedNetworkNumber("/Tuning/lengthOffsetMeters", limelightIO.getCameraToRobotCenter().getX()); 
                        var widthOffsetMeters = new LoggedNetworkNumber("/Tuning/widthOffsetMeters", limelightIO.getCameraToRobotCenter().getY());
                        var heightOffsetMeters = new LoggedNetworkNumber("/Tuning/heightOffsetMeters", limelightIO.getCameraToRobotCenter().getZ());
                        var rot = limelightIO.getCameraToRobotCenter().getRotation();
                        limelightIO.registerTransform3dWithTwistToRobotCenterSupplier(
                            () -> {
                                Transform3d cameraPoseShooterBaseRelative =
                                        new Transform3d(ShooterSubsystemConstants.SHOOTER_BASE_HOME_POSE.getTranslation(), ShooterSubsystemConstants.SHOOTER_BASE_HOME_POSE.getRotation())
                                                .inverse().plus(new Transform3d(new Translation3d(lengthOffsetMeters.get(), widthOffsetMeters.get(), heightOffsetMeters.get()), rot));
                                Pose3d cameraPoseRobotRelative = shooterSubsystem.getShooterBasePose3d().plus(cameraPoseShooterBaseRelative);
                                return new Odometry3dStamped(Timer.getFPGATimestamp(), cameraPoseRobotRelative, shooterSubsystem.getShooterBaseTwist3d());
                            }
                        );
                    }
                    break;
            }
        }
        visionSubsystem = new VisionSubsystem(visionIOs);

        ledSubsystem = new LEDSubsystem(new LEDIOCANdle(paramFileName));

        operatorDashboard = new OperatorDashboard();

        superstructure = new Superstructure(
                swerveSubsystem,
                visionSubsystem,
                intakeSubsystem,
                shooterSubsystem,
                climbSubsystem,
                ledSubsystem,
                // new TogglesIOHardware(paramFileName),
                operatorDashboard);

        configureBindings();
    }

    private void configureBindings() {
        // new Trigger(superstructure::hasHomeButtonBeenPressed)
        //         .onTrue(instantCommand(() -> {
        //                     armSubsystem.tareAllAxesUsingButtonValues();
        //                     climberSubsystem.tareCarriage();
        //                 })
        //                 .alongWith(instantCommand(() ->
        //                         ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_ZEROED))));
        // new Trigger(superstructure::hasSwitchValueChanged).onTrue(instantCommand(() -> {
        //     var neutralMode = superstructure.getNeutralMode();
        //     armSubsystem.setNeutralMode(neutralMode);
        //     climberSubsystem.setCarriageNeutralMode(neutralMode);
        // }));

        driver.start().onTrue(new InstantCommand(visionSubsystem::enableSeedingVisionIMUs)
                                    .alongWith(new InstantCommand(swerveSubsystem::resetRotationBasedOnAlliance))
                                    .andThen(new InstantCommand(visionSubsystem::disableSeedingVisionIMUs)));

        driver.a().onTrue(new InstantCommand(() -> swerveSubsystem.resetTranslationAndRotation(Constants.SuperstructureConstants.ForceRelocalizeLocations.getAllianceLeftCornerPose())));
        driver.b().onTrue(new InstantCommand(() -> swerveSubsystem.resetTranslationAndRotation(Constants.SuperstructureConstants.ForceRelocalizeLocations.getAllianceRightCornerPose())));

        operator.leftStick()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.CLIMB_LEFT_L1, true));
        
        operator.rightStick()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE, true));
                    
        operator.back()
                .onTrue(instantCommand(superstructure::toggleManualOverride));

        operator.a()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.SCORE_WHILE_INTAKE))
                .onFalse(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE));

        operator.b()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.INTAKE))
                .onFalse(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE));

        operator.x()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.SCORE))
                .onFalse(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE));

        operator.y()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.PASS_FUELS_TO_ALLIANCE))
                .onFalse(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE));

        operator.leftBumper()
                .onTrue(new InstantCommand(() -> intakeSubsystem.enableUnclogOverride()))
                .onFalse(new InstantCommand(() -> intakeSubsystem.disableUnclogOverride()));

        operator.leftTrigger()
                .whileTrue(new InstantCommand(() -> shooterSubsystem.enableRejectFuelOverride()))
                .whileFalse(new InstantCommand(() -> shooterSubsystem.disableRejectFuelOverride()));

        operator.rightBumper()
                .onTrue(superstructure.setStateCommand(Superstructure.WantedSuperState.EXTENSION_UP))
                .onFalse(superstructure.setStateCommand(Superstructure.WantedSuperState.DEFAULT_STATE));

        // // Pitch axis (axis 1)
        // controller.axisGreaterThan(1, 0.5)
        //     .onTrue(Commands.runOnce(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.TEMPORARY_PITCH_DOWN)));

        // controller.axisLessThan(1, -0.5)
        //     .onTrue(Commands.runOnce(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.TEMPORARY_PITCH_UP)));

        // // Return to OFF when axis returns to deadband
        // operator.axisGreaterThan(1, -0.5)
        //     .and(operator.axisLessThan(1, 0.5))
        //     .whileTrue(Commands.run(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.OFF)));

        // controller.axisGreaterThan(0, 0.5)
        //     .onTrue(Commands.runOnce(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.TEMPORARY_TURRET_ROT_RIGHT)));

        // // Turret rotate left
        // controller.axisLessThan(0, -0.5)
        //     .onTrue(Commands.runOnce(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.TEMPORARY_TURRET_ROT_LEFT)));

        // // Turret OFF when axis returns to deadband
        // operator.axisGreaterThan(0, -0.5)
        //     .and(operator.axisLessThan(0, 0.5))
        //     .whileTrue(Commands.run(
        //         () -> shooterSubsystem.setWantedState(
        //             ShooterSubsystem.WantedState.OFF)));
    }

    public String getParamFileName() {
        return paramFileName;
    }

    public LEDSubsystem getLedSubsystem() {
        return ledSubsystem;
    }

    public SwerveSubsystem getSwerveSubsystem() {
        return swerveSubsystem;
    }

    public VisionSubsystem getVisionSubsystem() {
        return visionSubsystem;
    }

    public Superstructure getSuperstructure() {
        return superstructure;
    }

    public IntakeSubsystem getIntakeSubsystem(){
        return intakeSubsystem;
    }

    public ShooterSubsystem getShooterSubsystem(){
        return shooterSubsystem;
    }

    private static InstantCommand instantCommand(Runnable runnable) {
        return new InstantCommand(runnable) {
            @Override
            public boolean runsWhenDisabled() {
                return true;
            }
        };
    }
}
