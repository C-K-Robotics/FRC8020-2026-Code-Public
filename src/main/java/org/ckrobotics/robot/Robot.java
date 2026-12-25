/************************ FRC 8020 *************************/
/* Copyright (c) 2025 C.K. Robotics. All rights reserved.  */
/***********************************************************/
package org.ckrobotics.robot;

import java.lang.reflect.Field;

import org.ckrobotics.robot.autos.AutoChooser;
import org.ckrobotics.robot.commands.ResetSwervePose;
import org.ckrobotics.robot.commands.TimedFlashLEDCommand;
import org.ckrobotics.robot.config.RobotIdentity;
import org.ckrobotics.robot.constants.Constants;
import org.ckrobotics.robot.subsystems.Superstructure;
import org.ckrobotics.robot.subsystems.led.LEDSubsystem;
import org.ckrobotics.robot.util.Elastic;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.unicore.lib.util.DummyLogReceiver;
import org.unicore.lib.util.MacAddressUtil;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class Robot extends LoggedRobot {

    private static final double loopOverrunWarningTimeout = 0.2;

    private AutoChooser autoChooser;

    private RobotContainer robotContainer;

    private final Field2d field2d = new Field2d();

    @Override
    public void robotInit() {
        // Record build metadata
        Logger.recordMetadata("ProjectName", BuildInfo.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildInfo.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildInfo.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildInfo.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildInfo.GIT_BRANCH);
        // Record robot metadata
        Logger.recordMetadata("Robot Identity", RobotIdentity.getIdentity().name());
        Logger.recordMetadata("Mac Address", MacAddressUtil.getMACAddress());

        switch (BuildInfo.DIRTY) {
            case 0:
                Logger.recordMetadata("GitStatus", "All changes committed");
                break;
            case 1:
                Logger.recordMetadata("GitStatus", "Uncomitted changes");
                break;
            default:
                Logger.recordMetadata("GitStatus", "Unknown");
                break;
        }

        // Set up data receivers & replay source
        var currentMode = RobotIdentity.getMode();
        System.out.println("Current Mode: " + currentMode);
        switch (currentMode) {
            case REAL:
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                RobotController.setBrownoutVoltage(6.0);
                break;

            case SIM:
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case REPLAY:
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                // Pull the replay log from AdvantageScope (or prompt the user)
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
                // Save outputs to a new log
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        SignalLogger.enableAutoLogging(false);

        Logger.addDataReceiver(new DummyLogReceiver());

        // Start AdvantageKit logger
        Logger.start();

        // Adjust loop overrun warning timeout
        try {
            Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
            watchdogField.setAccessible(true);
            Watchdog watchdog = (Watchdog) watchdogField.get(this);
            watchdog.setTimeout(loopOverrunWarningTimeout);
        } catch (Exception e) {
            DriverStation.reportWarning("Failed to disable loop overrun warnings.", false);
        }
        CommandScheduler.getInstance().setPeriod(loopOverrunWarningTimeout);

        robotContainer = new RobotContainer();

        // auto chooser
        autoChooser = AutoChooser.create(robotContainer);

        // reset swerve smartdashboard
        SmartDashboard.putData("Reset Swerve Pose", 
                new ResetSwervePose(
                        new InstantCommand(() -> robotContainer
                                        .getSwerveSubsystem()
                                        .resetSimulationWorldPose(
                                                autoChooser.getStartingPose().orElse(new Pose2d()))) {
                            @Override
                            public boolean runsWhenDisabled() {
                                return true;
                            }
                        }
                        .andThen(
                            new InstantCommand(() -> robotContainer
                                            .getSwerveSubsystem()
                                            .resetTranslationAndRotation(
                                                    autoChooser.getStartingPose().orElse(new Pose2d()))){
                                    @Override
                                    public boolean runsWhenDisabled() {
                                        return true;
                                    }
                            }
                        )
                        .andThen(
                            new TimedFlashLEDCommand(
                                    robotContainer.getSuperstructure(),
                                    robotContainer.getLedSubsystem(),
                                    LEDSubsystem.WantedState.DISPLAY_POSE_RESET,
                                    2.0)
                        )
                        .andThen(
                            new InstantCommand(() -> robotContainer
                                    .getSuperstructure()
                                    .toggleHasPoseBeenSetForPrematch(true)) {
                                @Override
                                public boolean runsWhenDisabled() {
                                    return true;
                                }
                            }
                        )
                )
        );
        SmartDashboard.putData("Field", field2d);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        field2d.setRobotPose(RobotState.getInstance().getRobotPoseFromSwerveDriveOdometry());
        SmartDashboard.updateValues();
        if (Robot.isSimulation()) {
            DriverStation.silenceJoystickConnectionWarning(Constants.SILENCE_JOYSTICK_WARNINGS_IN_SIMULATOR);
        }

        // For Custom Elastic Dashboard (Credit: FRC 1690)
        SmartDashboard.putNumber("Field/RobotX", RobotState.getInstance().getRobotPoseFromSwerveDriveOdometry().getX());
        SmartDashboard.putNumber("Field/RobotY", RobotState.getInstance().getRobotPoseFromSwerveDriveOdometry().getY());
        SmartDashboard.putNumber("Field/RobotHeading", RobotState.getInstance().getRobotPoseFromSwerveDriveOdometry().getRotation().getDegrees());
    }

    @Override
    public void disabledInit() {
        autoChooser.reset(Constants.autoChooserName);
        robotContainer.getVisionSubsystem().setThrottleValue(0);
        robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.DEFAULT_STATE);
    }

    @Override
    public void disabledPeriodic() {
        autoChooser.update();
    }

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        Elastic.selectTab("Autonomous");
        robotContainer.getVisionSubsystem().setThrottleValue(0);
        autoChooser.getSelectedCommand().ifPresent(CommandScheduler.getInstance()::schedule);
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        Elastic.selectTab("Teleoperated");
        robotContainer.getVisionSubsystem().setThrottleValue(0);
        robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.DEFAULT_STATE);
    }

    @Override
    public void testInit() {
        Elastic.selectTab("Test");
        CommandScheduler.getInstance().cancelAll();

        // Temporarily states for testing function, will be replaced by better testing method
        SmartDashboard.putData("Test Turret Rot Right", 
            new InstantCommand(() -> robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.TEST_TURRET_ROT_RIGHT))
        );
        SmartDashboard.putData("Test Turret Rot Left", 
            new InstantCommand(() -> robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.TEST_TURRET_ROT_LEFT))
        );
        SmartDashboard.putData("Test Pitch Up", 
            new InstantCommand(() -> robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.TEST_PITCH_UP))
        );
        SmartDashboard.putData("Test Pitch Down", 
            new InstantCommand(() -> robotContainer.getSuperstructure().setWantedSuperState(Superstructure.WantedSuperState.TEST_PITCH_DOWN))
        );
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void simulationInit() {
        Elastic.selectTab("Simulation");

        // Set up simulation mechanisms for subsystems
        robotContainer.getIntakeSubsystem().registerSimulation(
                robotContainer.getSwerveSubsystem().getSimulationDriveTrain());
        robotContainer.getShooterSubsystem().registerSimulation(
                robotContainer.getIntakeSubsystem().getSimulationIntake(),
                robotContainer.getSwerveSubsystem()::getSimulationPose,
                robotContainer.getSwerveSubsystem()::getChassisSpeeds); // should be sim speeds, but trivial is close enough for now
        robotContainer.getVisionSubsystem().registerSimulationPoseSupplier(robotContainer.getSwerveSubsystem()::getSimulationPose);
    }

    @Override
    public void simulationPeriodic() {
    }
}
