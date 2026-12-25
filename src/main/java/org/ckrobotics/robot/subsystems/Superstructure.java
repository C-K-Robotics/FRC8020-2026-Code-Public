package org.ckrobotics.robot.subsystems;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.ckrobotics.robot.RobotState;
import org.ckrobotics.robot.constants.Constants;
import org.ckrobotics.robot.subsystems.climb_template.ClimbSubsystem;
import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystem;
import org.ckrobotics.robot.subsystems.led.LEDSubsystem;
import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystem;
import org.ckrobotics.robot.util.OperatorDashboard;
import org.ckrobotics.robot.util.hub.HubIO;
import org.ckrobotics.robot.util.hub.HubIOFMS;
import org.ckrobotics.robot.util.hub.HubIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;
import org.unicore.lib.swerve.SwerveSubsystem;
import org.unicore.lib.swerve.SwerveSubsystem.SwerveDriveObservation;
import org.unicore.lib.util.geometry.Geometry.Pose2dWithStdDevsStamped;
import org.unicore.lib.vision.VisionSubsystem;
import org.unicore.lib.vision.VisionSubsystem.AprilTagObservation;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class Superstructure extends SubsystemBase {
    private final SwerveSubsystem swerveSubsystem;
    private final VisionSubsystem visionSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final ShooterSubsystem shooterSubsystem;
    private final ClimbSubsystem climbSubsystem;
    private final LEDSubsystem ledSubsystem;

    private final OperatorDashboard operatorDashboard;

    // private final TogglesIO togglesIO;
    // private final TogglesIOInputsAutoLogged toggleInputs = new TogglesIOInputsAutoLogged();

    private final HubIO hubIO;
    private final HubIOInputsAutoLogged hubInputs = new HubIOInputsAutoLogged();

    private final CommandXboxController driver = new CommandXboxController(0);
    private final CommandXboxController operator = new CommandXboxController(1);

    private boolean isManualOverride = false;
    private Constants.SuperstructureConstants.AutomationLevel automationLevel =
            Constants.SuperstructureConstants.AutomationLevel.AUTO_SCORE;

    private enum ControllerPOV {
        UP(0),
        RIGHT(90),
        DOWN(180),
        LEFT(270),
        NEUTRAL(-1);

        private int value;
        private static Map<Integer, ControllerPOV> povStateMap = new HashMap<>();

        ControllerPOV(int povValue) {
            this.value = povValue;
        }

        static {
            for (ControllerPOV pov : values()) {
                povStateMap.put(pov.value, pov);
            }
        }

        static ControllerPOV fromPovValue(int povValue) {
            return povStateMap.getOrDefault(povValue, NEUTRAL);
        }
    }

    private ControllerPOV previousOperatorPOV = ControllerPOV.NEUTRAL;
    private ShooterSubsystem.WantedState previousShooterWantedState = ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE;

    public enum WantedSuperState {
        HOME,
        STOPPED,
        DEFAULT_STATE,
        FORCE_RELOCALIZE,
        MOVE_TO_NEUTRAL_NEAREST_PATH,
        MOVE_TO_ALLIANCE_NEAREST_PATH,
        MOVE_TO_OUTPOST,
        MOVE_TO_TOWER,
        MOVE_TO_DEPOT,
        INTAKE,
        SCOUT_AND_INTAKE,
        SCORE,
        SCORE_AND_HOLD,
        SCORE_OUTPOST_AUTO,
        SCORE_WHILE_INTAKE,
        PASS_FUELS_TO_ALLIANCE,
        EXTENSION_UP,
        TEST_TURRET_ROT_RIGHT,
        TEST_TURRET_ROT_LEFT,
        TEST_PITCH_UP,
        TEST_PITCH_DOWN,
        CLIMB_LEFT_L1,
        // CLIMB_LEFT_L2,
        // CLIMB_LEFT_L3,
        CLIMB_RIGHT_L1,
        // CLIMB_RIGHT_L2,
        // CLIMB_RIGHT_L3,
        ;
    }

    public enum CurrentSuperState {
        HOME,
        STOPPED,
        DEFAULT_AUTO,
        DEFAULT_TELEOP,
        FORCE_RELOCALIZE_HUB_FACES,     // TODO: determine relocalize locations
        FORCE_RELOCALIZE_OUTPOST,
        FORCE_RELOCALIZE_TOWER,
        MOVE_TO_NEUTRAL_NEAREST_PATH,
        MOVE_TO_ALLIANCE_NEAREST_PATH,
        MOVE_TO_OUTPOST,
        MOVE_TO_TOWER,
        MOVE_TO_DEPOT,
        INTAKE_AUTO,
        INTAKE_TELEOP,
        SCOUT_AND_INTAKE,
        SCORE_AUTO,
        SCORE_TELEOP,
        SCORE_AND_HOLD_AUTO,
        SCORE_OUTPOST_AUTO,
        SCORE_WHILE_INTAKE_AUTO,
        SCORE_WHILE_INTAKE_TELEOP,
        PASS_FUELS_TO_ALLIANCE,
        EXTENSION_UP,
        TESTING_TURRET_ROT_RIGHT,
        TESTING_TURRET_ROT_LEFT,
        TESTING_PITCH_UP,
        TESTING_PITCH_DOWN,
        CLIMB_LEFT_L1,
        // CLIMB_LEFT_L2,
        // CLIMB_LEFT_L3,
        CLIMB_RIGHT_L1,
        // CLIMB_RIGHT_L2,
        // CLIMB_RIGHT_L3,
        ;
    }

    private final List<CurrentSuperState> INTAKE_STATES = List.of(
            CurrentSuperState.INTAKE_AUTO,
            CurrentSuperState.INTAKE_TELEOP,
            CurrentSuperState.SCOUT_AND_INTAKE,
            CurrentSuperState.SCORE_WHILE_INTAKE_AUTO,
            CurrentSuperState.SCORE_WHILE_INTAKE_TELEOP
    );

    private final List<CurrentSuperState> SCORE_STATES = List.of(
            CurrentSuperState.SCORE_AUTO,
            CurrentSuperState.SCORE_TELEOP,
            CurrentSuperState.SCORE_WHILE_INTAKE_AUTO,
            CurrentSuperState.SCORE_WHILE_INTAKE_TELEOP,
            CurrentSuperState.SCORE_OUTPOST_AUTO
    );

    private final List<CurrentSuperState> CLIMB_STATES = List.of(
            CurrentSuperState.CLIMB_LEFT_L1,
            // CurrentSuperState.CLIMB_LEFT_L2,
            // CurrentSuperState.CLIMB_LEFT_L3,
            CurrentSuperState.CLIMB_RIGHT_L1
            // CurrentSuperState.CLIMB_RIGHT_L2,
            // CurrentSuperState.CLIMB_RIGHT_L3
    );

    private WantedSuperState wantedSuperState = WantedSuperState.STOPPED;
    private CurrentSuperState currentSuperState = CurrentSuperState.STOPPED;
    private CurrentSuperState previousSuperState;

    private boolean hasDriveToPointSetPointBeenSet = false;

    private NeutralModeValue pastSwitchValue = NeutralModeValue.Brake;

    private boolean hasPoseBeenResetPrematch = false;

    private boolean allowExternalCommandToAccessLEDS = false;

    public Superstructure(
            SwerveSubsystem swerve,
            VisionSubsystem vision,
            IntakeSubsystem intake,
            ShooterSubsystem shooter,
            ClimbSubsystem climb,
            LEDSubsystem ledSubsystem,
            // TogglesIO togglesIO,
            OperatorDashboard operatorDashboard) {
        this.swerveSubsystem = swerve;
        this.visionSubsystem = vision;
        this.intakeSubsystem = intake;
        this.shooterSubsystem = shooter;
        this.climbSubsystem = climb;
        this.ledSubsystem = ledSubsystem;
        // this.togglesIO = togglesIO;
        this.operatorDashboard = operatorDashboard;

        this.hubIO = new HubIOFMS();

        // Functions that need to run every periodic cycle can register themselves here
        this.swerveSubsystem.registerPeriodicFunction(
            (inputs) -> {
                RobotState.getInstance().addPoseObservation(new SwerveDriveObservation(inputs.Pose, inputs.Speeds));
                swerveSubsystem.setOdometryStdDevs(VecBuilder.fill(0.05, 0.05, 0.015));
            }
        );

        this.visionSubsystem.registerPeriodicFunction(
            (observations) -> {
                RobotState.getInstance().addVisionObservation(observations.toArray(new AprilTagObservation[0]));
                if (!observations.isEmpty()) {
                    var fusedPoseWithStdDevsStamped = fuseVisionPoseMeasurements(observations.toArray(new AprilTagObservation[0]));
                    // Sanity check for values that contain NAN
                    if (!Double.isNaN(fusedPoseWithStdDevsStamped.pose().getX()) && 
                        !Double.isNaN(fusedPoseWithStdDevsStamped.pose().getY()) &&
                        !Double.isNaN(fusedPoseWithStdDevsStamped.pose().getRotation().getRadians())) {
                        swerveSubsystem.acceptMeasurement(fusedPoseWithStdDevsStamped);
                    } else {
                        DriverStation.reportError("Fused pose contained NaN! Skipping frame.", false);
                    }
                }
            }
        );
    }

    // TODO: Refine fusion algorithm
    private static final double VISION_LARGE_VARIANCE_THRESHOLD = 1e6; // Tunable threshold for determining when to ignore a measurement
    private Pose2dWithStdDevsStamped fuseVisionPoseMeasurements(AprilTagObservation... observations) {
        Pose2dWithStdDevsStamped fusedPoseStamped = observations[0].robotPoseFromCamera();
        for (AprilTagObservation obs : observations) {
            if (obs == observations[0]) continue; // Skip the first observation since it's used as the initial pose
            var a = fusedPoseStamped;
            var b = obs.robotPoseFromCamera();

            // Ensure b is the newer measurement
            if (b.timestampSeconds() < a.timestampSeconds()) {
                Pose2dWithStdDevsStamped tmp = a;
                a = b;
                b = tmp;
            }

            // Preview both estimates to the same timestamp
            Transform2d a_T_b =
                    this.swerveSubsystem.getFieldRelativeRobotPoseBuffer().getSample(b.timestampSeconds()).get()
                            .minus(this.swerveSubsystem.getFieldRelativeRobotPoseBuffer().getSample(a.timestampSeconds()).get());

            double dt = b.timestampSeconds() - a.timestampSeconds();
            // If it exceeds 5 m/s, reject the fusion attempt for this tag.
            if (dt > 1e-6) {
                double speedMetersPerSecond = a_T_b.getTranslation().getNorm() / dt;
                if (speedMetersPerSecond > 5.0) {
                    DriverStation.reportWarning("Vision Fusion Rejected: Calculated speed was " + speedMetersPerSecond + " m/s", false);
                    continue; 
                }
            }

            Pose2d poseA = a.pose().transformBy(a_T_b);
            Pose2d poseB = b.pose();

            Logger.recordOutput("Subsystems/Vision/PoseA", a_T_b);

            // Inverse‑variance weighting
            var varianceA =
                    a.stdDevs().elementTimes(a.stdDevs());
            var varianceB =
                    b.stdDevs().elementTimes(b.stdDevs());

            Rotation2d fusedHeading = poseB.getRotation();
            if (varianceA.get(2, 0) < VISION_LARGE_VARIANCE_THRESHOLD
                    && varianceB.get(2, 0) < VISION_LARGE_VARIANCE_THRESHOLD
                    && (varianceA.get(2, 0) != 0.0 && varianceB.get(2, 0) != 0.0)) {
                fusedHeading =
                        new Rotation2d(
                                poseA.getRotation().getCos() / varianceA.get(2, 0)
                                        + poseB.getRotation().getCos() / varianceB.get(2, 0),
                                poseA.getRotation().getSin() / varianceA.get(2, 0)
                                        + poseB.getRotation().getSin() / varianceB.get(2, 0));
            }

            double weightAx = 1.0 / varianceA.get(0, 0);
            double weightAy = 1.0 / varianceA.get(1, 0);
            double weightBx = 1.0 / varianceB.get(0, 0);
            double weightBy = 1.0 / varianceB.get(1, 0);

            Pose2d fusedPose =
                    new Pose2d(
                            new Translation2d(
                                    (poseA.getTranslation().getX() * weightAx
                                                    + poseB.getTranslation().getX() * weightBx)
                                            / (weightAx + weightBx),
                                    (poseA.getTranslation().getY() * weightAy
                                                    + poseB.getTranslation().getY() * weightBy)
                                            / (weightAy + weightBy)),
                            fusedHeading);

            double fusedVarianceZ = varianceB.get(2, 0);
            if (varianceA.get(2, 0) != 0.0 && varianceB.get(2, 0) != 0.0) {
                fusedVarianceZ = 1.0 / (1.0 / varianceA.get(2, 0) + 1.0 / varianceB.get(2, 0));
            }

            Matrix<N3, N1> fusedStdDev =
                    VecBuilder.fill(
                            Math.max(Math.sqrt(1.0 / (weightAx + weightBx)), 1e-6),
                            Math.max(Math.sqrt(1.0 / (weightAy + weightBy)), 1e-6),
                            Math.max(Math.sqrt(fusedVarianceZ), 1e-6));

            fusedPoseStamped = new Pose2dWithStdDevsStamped(b.timestampSeconds(), fusedPose, fusedStdDev);
        }
        Logger.recordOutput("Subsystems/Vision/FusedPose", fusedPoseStamped.pose());
        Logger.recordOutput("Subsystems/Vision/StdDevs", new double[] {
                fusedPoseStamped.stdDevs().get(0, 0),
                fusedPoseStamped.stdDevs().get(1, 0),
                fusedPoseStamped.stdDevs().get(2, 0)});
        return fusedPoseStamped;
    }

    @Override
    public void periodic() {
        // pastSwitchValue = toggleInputs.switchValue;
        // togglesIO.updateInputs(toggleInputs);
        // Logger.processInputs("Toggles", toggleInputs);

        // if (DriverStation.isAutonomous() && DriverStation.isEnabled()) {
        //     scoringDirection = Constants.SuperstructureConstants.ScoringDirection.BACK;
        // } else if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.ROTATION) {
        //     scoringDirection = RobotState.getInstance().getScoringDirection();
        // } else {
        //     scoringDirection = RobotState.getInstance()
        //             .getClosestRotationToFaceNearestReefFace()
        //             .getSecond();
        // }

        // Update Hub Status
        hubIO.updateInputs(hubInputs);
        Logger.processInputs("Superstructure/Hub", hubInputs);

        Logger.recordOutput("Superstructure/IsManualOverride", isManualOverride);
        Logger.recordOutput("Superstructure/hasProfileBeenSet", hasDriveToPointSetPointBeenSet);

        automationLevel = operatorDashboard.getAutomationLevel();

        Logger.recordOutput("Superstructure/WantedSuperState", wantedSuperState);
        Logger.recordOutput("Superstructure/CurrentSuperState", currentSuperState);
        Logger.recordOutput("Superstructure/PreviousSuperState", previousSuperState);

        currentSuperState = handStateTransitions();
        applyStates();

        if (DriverStation.isDisabled() && !allowExternalCommandToAccessLEDS) {
            if (driver.povLeft().getAsBoolean()) {
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_CONTROLLERS_ACTIVE);
            // } else if (!armSubsystem.hasHomeCompleted() && currentSuperState != CurrentSuperState.HOME) {
            //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_NOT_ZEROED);
            // } else if (armSubsystem.reachedSetpoint(ArmPoseConstants.KICKSTAND_POSITION)
            //         && toggleInputs.switchValue == NeutralModeValue.Brake
            //         && hasCoral()
            //         && climbSubsystem.isCarriageAtPosition(0.0)) {
            //     ledSubsystem.setWantedAction(
            //             hasPoseBeenResetPrematch
            //                     ? LEDSubsystem.WantedState.DISPLAY_READY_FOR_MATCH
            //                     : LEDSubsystem.WantedState.DISPLAY_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH);
            } else {
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_ZEROED);
            }
        } else if (DriverStation.isAutonomous() && DriverStation.isEnabled()) {
            ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_OFF);
        }

        // if (!climbSubsystem.isCarriageAtPosition(0.0)
        //         && armSubsystem.getWantedArmPose() != null
        //         && currentSuperState != CurrentSuperState.HOME) {
        //     armSubsystem.setWantedState(
        //             ArmSubsystem.WantedState.MOVE_TO_POSITION,
        //             new ArmPosition(
        //                     armSubsystem.getWantedArmPose().getExtensionLengthMeters(),
        //                     armSubsystem.getWantedArmPose().getShoulderAngleRot2d(),
        //                     Rotation2d.fromDegrees(Math.min(
        //                             armSubsystem
        //                                     .getWantedArmPose()
        //                                     .getWristAngleRot2d()
        //                                     .getDegrees(),
        //                             40.0))));
        // }
    }

    private CurrentSuperState handStateTransitions() {
        previousSuperState = currentSuperState;
        switch (wantedSuperState) {
            default:
                currentSuperState = CurrentSuperState.STOPPED;
                break;
            case HOME:
                currentSuperState = CurrentSuperState.HOME;
                break;
            case DEFAULT_STATE:
                if (DriverStation.isAutonomous()) {
                    currentSuperState = CurrentSuperState.DEFAULT_AUTO;
                } else {
                    currentSuperState = CurrentSuperState.DEFAULT_TELEOP;
                }
                break;
            case FORCE_RELOCALIZE:
                // TODO: Change this to be more intelligent about where it should force relocalize to based on the current robot pose and the field layout
                currentSuperState = CurrentSuperState.FORCE_RELOCALIZE_HUB_FACES;
                break;
            case MOVE_TO_ALLIANCE_NEAREST_PATH:
                currentSuperState = CurrentSuperState.MOVE_TO_ALLIANCE_NEAREST_PATH;
                break;
            case MOVE_TO_NEUTRAL_NEAREST_PATH:
                currentSuperState = CurrentSuperState.MOVE_TO_NEUTRAL_NEAREST_PATH;
                break;
            case MOVE_TO_OUTPOST:
                currentSuperState = CurrentSuperState.MOVE_TO_OUTPOST;
                break;
            case MOVE_TO_TOWER:
                currentSuperState = CurrentSuperState.MOVE_TO_TOWER;
                break;
            case MOVE_TO_DEPOT:
                currentSuperState = CurrentSuperState.MOVE_TO_DEPOT;
                break;
            case INTAKE:
                currentSuperState = DriverStation.isAutonomous()
                        ? CurrentSuperState.INTAKE_AUTO
                        : CurrentSuperState.INTAKE_TELEOP;
                break;
            case SCOUT_AND_INTAKE:
                currentSuperState = CurrentSuperState.SCOUT_AND_INTAKE;
                break;
            case SCORE:
                currentSuperState = DriverStation.isAutonomous()
                        ? CurrentSuperState.SCORE_AUTO
                        : CurrentSuperState.SCORE_TELEOP;
                break;
            case SCORE_AND_HOLD:
                currentSuperState = CurrentSuperState.SCORE_AND_HOLD_AUTO;
                break;
            case SCORE_OUTPOST_AUTO:
                currentSuperState = CurrentSuperState.SCORE_OUTPOST_AUTO;
                break;
            case SCORE_WHILE_INTAKE:
                currentSuperState = DriverStation.isAutonomous()
                        ? CurrentSuperState.SCORE_WHILE_INTAKE_AUTO
                        : CurrentSuperState.SCORE_WHILE_INTAKE_TELEOP;
                break;
            case PASS_FUELS_TO_ALLIANCE:
                currentSuperState = CurrentSuperState.PASS_FUELS_TO_ALLIANCE;
                break;
            case EXTENSION_UP:
                currentSuperState = CurrentSuperState.EXTENSION_UP;
                break;
            case TEST_TURRET_ROT_RIGHT:
                currentSuperState = CurrentSuperState.TESTING_TURRET_ROT_RIGHT;
                break;
            case TEST_TURRET_ROT_LEFT:
                currentSuperState = CurrentSuperState.TESTING_TURRET_ROT_LEFT;
                break;
            case TEST_PITCH_UP:
                currentSuperState = CurrentSuperState.TESTING_PITCH_UP;
                break;
            case TEST_PITCH_DOWN:
                currentSuperState = CurrentSuperState.TESTING_PITCH_DOWN;
                break;
            case CLIMB_LEFT_L1:
                currentSuperState = CurrentSuperState.CLIMB_LEFT_L1;
                break;
            // case CLIMB_LEFT_L2:
            //     currentSuperState = CurrentSuperState.CLIMB_LEFT_L2;
            //     break;
            // case CLIMB_LEFT_L3:
            //     currentSuperState = CurrentSuperState.CLIMB_LEFT_L3;
            //     break;
            case CLIMB_RIGHT_L1:
                currentSuperState = CurrentSuperState.CLIMB_RIGHT_L1;
                break;
            // case CLIMB_RIGHT_L2:
            //     currentSuperState = CurrentSuperState.CLIMB_RIGHT_L2;
            //     break;
            // case CLIMB_RIGHT_L3:
            //     currentSuperState = CurrentSuperState.CLIMB_RIGHT_L3;
            //     break;
        }
        return currentSuperState;
    }

    private void applyStates() {
        if (CLIMB_STATES.contains(previousSuperState) && !CLIMB_STATES.contains(currentSuperState)) {
            // climbeSubsystem.setWantedState(ClimbeSubsystem.WantedState.STOWED);
        }
        // if (previousSuperState != CurrentSuperState.INTAKE_ALGAE_FROM_REEF
        //         && currentSuperState == CurrentSuperState.INTAKE_ALGAE_FROM_REEF
        //         && armSubsystem.getCurrentExtensionPositionInMeters() > Units.inchesToMeters(30.0)) {
        //     doesArmNeedToGoToIntermediatePoseForReefAlgaePickup = true;
        //     hasArmReachedIntermediatePoseForReefAlgaePickup = false;
        //     hasDriveReachedIntermediatePoseForReefAlgaePickup = false;
        // } else if (currentSuperState == CurrentSuperState.INTAKE_ALGAE_FROM_REEF
        //         && (previousSuperState == CurrentSuperState.SCORE_LEFT_TELEOP_L2
        //                 || previousSuperState == CurrentSuperState.SCORE_RIGHT_TELEOP_L2)) {
        //     doesArmNeedToGoToIntermediatePoseForReefAlgaePickup = true;
        //     hasArmReachedIntermediatePoseForReefAlgaePickup = false;
        //     hasDriveReachedIntermediatePoseForReefAlgaePickup = false;
        // } else if (previousSuperState == CurrentSuperState.INTAKE_ALGAE_FROM_REEF
        //         && currentSuperState != CurrentSuperState.INTAKE_ALGAE_FROM_REEF) {
        //     doesArmNeedToGoToIntermediatePoseForReefAlgaePickup = false;
        // }
        switch (currentSuperState) {
            case HOME:
                home();
                break;
            case DEFAULT_AUTO:
                auto();
                break;
            case DEFAULT_TELEOP:
                teleop();
                break;
            case FORCE_RELOCALIZE_HUB_FACES:
                relocalizeWithObservationToBeUsed();
                break;
            case INTAKE_AUTO:
                intakeAuto();
                break;
            case INTAKE_TELEOP:
                intakeTeleop();
                break;
            case SCOUT_AND_INTAKE:
                scoutAndIntake();
                break;
            case SCORE_AUTO:
                scoreAuto();
                break;
            case SCORE_TELEOP:
                scoreTeleop();
                break;
            case SCORE_AND_HOLD_AUTO:
                scoreAndHoldAuto();
                break;
            case SCORE_OUTPOST_AUTO:
                scoreOutpostAuto();
                break;
            case SCORE_WHILE_INTAKE_AUTO:
                scoreWhileIntakeAuto();
                break;
            case SCORE_WHILE_INTAKE_TELEOP:
                scoreWhileIntakeTeleop();
                break;
            case PASS_FUELS_TO_ALLIANCE:
                passFuelsToAlliance();
                break;
            case EXTENSION_UP:
                extensionUp();
                break;
            case TESTING_TURRET_ROT_RIGHT:
                testingTurretRotRight();
                break;
            case TESTING_TURRET_ROT_LEFT:
                testingTurretRotLeft();
                break;
            case TESTING_PITCH_UP:
                testingPitchUp();
                break;
            case TESTING_PITCH_DOWN:
                testingPitchDown();
                break;
            case CLIMB_LEFT_L1:
                manualClimb();
                break;
            case CLIMB_RIGHT_L1:
                manualClimb();
                break;
            case STOPPED:
                stopped();
                break;
            default:
                break;
        }
    }

    private void teleopVelocityCoefficientHandler() {
        if (driver.rightTrigger().getAsBoolean()) {
            swerveSubsystem.setTeleopVelocityCoefficient(Constants.SuperstructureConstants.REDUCED_LEVEL_ONE_TELEOP_TRANSLATION_COEFFICIENT);
            swerveSubsystem.setRotationVelocityCoefficient(Constants.SuperstructureConstants.REDUCED_LEVEL_ONE_TELEOP_ROTATION_COEFFICIENT);
        } else if (driver.rightBumper().getAsBoolean()) {
            swerveSubsystem.setTeleopVelocityCoefficient(Constants.SuperstructureConstants.REDUCED_LEVEL_TWO_TELEOP_TRANSLATION_COEFFICIENT);
            swerveSubsystem.setRotationVelocityCoefficient(Constants.SuperstructureConstants.REDUCED_LEVEL_TWO_TELEOP_ROTATION_COEFFICIENT);
        } else {
            swerveSubsystem.setTeleopVelocityCoefficient(Constants.SuperstructureConstants.REGULAR_TELEOP_TRANSLATION_COEFFICIENT);
            swerveSubsystem.setRotationVelocityCoefficient(Constants.SuperstructureConstants.REGULAR_TELEOP_ROTATION_COEFFICIENT);
        }
    }

    private void home() {
        ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROBOT_ZERO_ACTION);

        // if (armSubsystem.hasHomeCompleted() && previousSuperState == CurrentSuperState.HOME) {
        //     armSubsystem.setWantedState(ArmSubsystem.WantedState.IDLE);
        // } else {
        //     armSubsystem.setWantedState(ArmSubsystem.WantedState.HOME);
        // }

        // if (climbSubsystem.hasHomeCompleted() && previousSuperState == CurrentSuperState.HOME) {
        //     climbSubsystem.setWantedState(ClimbSubsystem.WantedState.IDLE);
        // } else {
        //     climbSubsystem.setWantedState(ClimbSubsystem.WantedState.HOME);
        // }

        // if (armSubsystem.hasHomeCompleted()
        //         && climbSubsystem.hasHomeCompleted()
        //         && previousSuperState == CurrentSuperState.HOME) {
        //     setWantedSuperState(WantedSuperState.DEFAULT_STATE);
        // }
    }

    private void stopped() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.OFF);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.OFF);
        climbSubsystem.setWantedState(ClimbSubsystem.WantedState.OFF);
        teleopVelocityCoefficientHandler();

        // ledSubsystem.setWantedAction(
        //         armSubsystem.hasHomeCompleted()
        //                 ? LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_ZEROED
        //                 : LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_NOT_ZEROED);
    }

    private void teleop() {
        hasDriveToPointSetPointBeenSet = false;
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.EXTEND);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB);
        swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP_DRIVE);
        ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_DEFAULT);
        teleopVelocityCoefficientHandler();
        if (!allowExternalCommandToAccessLEDS) {
            // if (!armSubsystem.hasHomeCompleted()) {
            //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROBOT_ARM_NOT_ZEROED);
            // } else if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.POSE) {
            //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_POSE_BASED);
            // } else if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.ROTATION) {
            //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ROTATION_BASED);
            // }
        }

        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    private void auto() {
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB);
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.EXTEND);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.REJECT);
    }

    private void relocalizeWithObservationToBeUsed() {
        Logger.recordOutput("Superstructure/IsRelocalizing", false);
        var observation = getValidTagObservationForFuelScoring();
        if (observation.isPresent()) {
            Logger.recordOutput("Superstructure/IsRelocalizing", true);
            swerveSubsystem.resetTranslation(observation.get().robotPoseFromCamera().pose());
        }
    }

    private void intakeTeleop() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP_DRIVE);
        teleopVelocityCoefficientHandler();
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_INTAKING);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    private void intakeAuto() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_INTAKING);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    // TODO: Needs to work on the scout part of this state more, currently it's just a copy of the intake state
    private void scoutAndIntake() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCOUTING_AND_INTAKING);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    private void scoreTeleop() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.RETRACT);
        ControllerPOV currentPOV = ControllerPOV.fromPovValue(operator.getHID().getPOV());
        if (isManualOverride) {
            if (currentPOV != previousOperatorPOV && currentPOV != ControllerPOV.NEUTRAL) {
                ShooterSubsystem.WantedState shooterWantedState;
                switch (currentPOV) {
                    case UP -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_HUB_FRONT;
                    case RIGHT -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_TRENCH;
                    case DOWN -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_TOWER;
                    case LEFT -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_DEPOT;
                    default -> shooterWantedState = previousShooterWantedState;
                }
                shooterSubsystem.setWantedState(shooterWantedState);
                Logger.recordOutput("Superstructure/OperatorPOV", currentPOV);
                previousOperatorPOV = currentPOV;
                previousShooterWantedState = shooterWantedState;
            } else {
                shooterSubsystem.setWantedState(previousShooterWantedState);
            }
        } else {
            shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE);
        }

        swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP_DRIVE);
        if (!allowExternalCommandToAccessLEDS){
            if (shooterSubsystem.isReadyToShoot()){
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_AIM);
            }
            else {
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_DEFAULT);
            }
        }
        teleopVelocityCoefficientHandler();
        // var validTagId = RobotState.getInstance().getClosestTagId();
        // for (var observation : RobotState.getInstance().getAprilTagObservations()) {
        //     if (observation.tagId() == validTagId) {
        //         swerveSubsystem.resetTranslation(observation.robotPoseFromCamera().pose());
        //     }
        // }
    }

    private void scoreAuto() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.RETRACT);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE);
        // armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.L1_CORAL_FRONT);
    }

    private void scoreAndHoldAuto() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.HOLD);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE);
    }

    private void scoreOutpostAuto() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.SCORE_OUTPOST);
    }

    private void scoreWhileIntakeTeleop() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        ControllerPOV currentPOV = ControllerPOV.fromPovValue(operator.getHID().getPOV());
        if (isManualOverride) {
            if (currentPOV != previousOperatorPOV && currentPOV != ControllerPOV.NEUTRAL) {
                ShooterSubsystem.WantedState shooterWantedState;
                switch (currentPOV) {
                    case UP -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_HUB_FRONT;
                    case RIGHT -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_TRENCH;
                    case DOWN -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_TOWER;
                    case LEFT -> shooterWantedState = ShooterSubsystem.WantedState.SCORE_DEPOT;
                    default -> shooterWantedState = previousShooterWantedState;
                }
                shooterSubsystem.setWantedState(shooterWantedState);
                Logger.recordOutput("Superstructure/OperatorPOV", currentPOV);
                previousOperatorPOV = currentPOV;
                previousShooterWantedState = shooterWantedState;
            } else {
                shooterSubsystem.setWantedState(previousShooterWantedState);
            }
        } else {
            shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE);
        }

        swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP_DRIVE);
        ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_AIM);
        teleopVelocityCoefficientHandler();
        if (!allowExternalCommandToAccessLEDS){
            if (shooterSubsystem.isReadyToShoot()){
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_AIM);
            }
            else {
                ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_DEFAULT);
            }
        }
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCORING_WHILE_INTAKING);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    private void scoreWhileIntakeAuto() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB_AND_SCORE);
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCORING_WHILE_INTAKING);
        // climbSubsystem.setWantedState(ClimbSubsystem.WantedState.STOWED);
    }

    // private void moveAlgaeToNetPosition() {
    //     var rotation = FieldConstants.isBlueAlliance() ? Rotation2d.kZero : Rotation2d.k180deg;
    //     if (Math.abs(RobotState.getInstance()
    //                     .getRobotPoseFromSwerveDriveOdometry()
    //                     .getRotation()
    //                     .getDegrees())
    //             > 90) {
    //         rotation = Rotation2d.k180deg;
    //     } else {
    //         rotation = Rotation2d.kZero;
    //     }

    //     swerveSubsystem.setTargetRotation(rotation);

    //     // intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.HOLD_ALGAE);
    //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ALIGN_TO_BARGE);
    //     swerveSubsystem.setTeleopVelocityCoefficient(0.4);

    //     if (swerveSubsystem.isAtDesiredRotation()) {
    //         // armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.NET_ALGAE_PREP);
    //     }

    //     if (algaeEjectFlag) {
    //         // intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.EJECT_ALGAE);
    //         ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCORE_BARGE);
    //         swerveSubsystem.setTeleopVelocityCoefficient(0.0);
    //     }
    // }

    // private void moveAlgaeToProcessorPosition() {
    //     var rotation = FieldConstants.isBlueAlliance() ? Rotation2d.kCW_90deg : Rotation2d.kCCW_90deg;
    //     if (RobotState.getInstance()
    //                     .getRobotPoseFromSwerveDriveOdometry()
    //                     .getRotation()
    //                     .getDegrees()
    //             > 0) {
    //         rotation = Rotation2d.kCCW_90deg;
    //     } else {
    //         rotation = Rotation2d.kCW_90deg;
    //     }
    //     swerveSubsystem.setTargetRotation(rotation);
    //     // armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.PROCESSOR_ALGAE);
    //     // intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.HOLD_ALGAE);
    //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_ALIGN_TO_PROCESSOR);
    // }

    // TODO: replace with fixed shoot
    // private void scoreAlgaeNet() {
    //     swerveSubsystem.setTeleopVelocityCoefficient(0.0);
    //     if (swerveSubsystem.isAtDesiredRotation()) {
    //         // armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.NET_ALGAE);
    //     }
    //     // intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.EJECT_ALGAE);
    //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCORE_BARGE);
    // }

    // private void scoreAlgaeProcessor() {
    //     var rotation = FieldConstants.isBlueAlliance() ? Rotation2d.kCW_90deg : Rotation2d.kCCW_90deg;
    //     if (RobotState.getInstance()
    //                     .getRobotPoseFromSwerveDriveOdometry()
    //                     .getRotation()
    //                     .getDegrees()
    //             > 0) {
    //         rotation = Rotation2d.kCCW_90deg;
    //     } else {
    //         rotation = Rotation2d.kCW_90deg;
    //     }
    //     swerveSubsystem.setTargetRotation(rotation);
    //     // armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.PROCESSOR_ALGAE);
    //     // intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.EJECT_ALGAE_PROCESSOR);
    //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_SCORE_PROCESSOR);
    // }

    private void passFuelsToAlliance() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.COLLECT_FUEL);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_ALLIANCE_ZONE_CENTER_AND_PASS);
        // ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_PASSING_FUELS);
    }

    private void extensionUp() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.RETRACT);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.AIM_HUB);
    }

    // Temporarily states for testing function, will be replaced by better testing method
    private void testingTurretRotRight() {
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.TEST_TURRET_ROT_RIGHT);
    }

    private void testingTurretRotLeft() {
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.TEST_TURRET_ROT_LEFT);
    }

    private void testingPitchUp() {
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.TEST_PITCH_UP);
    }

    private void testingPitchDown() {
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.TEST_PITCH_DOWN);
    }

    private void automatedClimb() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.RETRACT);
        swerveSubsystem.setTeleopVelocityCoefficient(0.2);
        climbSubsystem.setWantedState(ClimbSubsystem.WantedState.CLIMB_EXTEND);
        if (operator.rightBumper().getAsBoolean()) {
            climbSubsystem.setWantedState(ClimbSubsystem.WantedState.CLIMB_HOLD);
        } else if (operator.rightTrigger().getAsBoolean()) {
            climbSubsystem.setWantedState(ClimbSubsystem.WantedState.CLIMB_RETRACT);
        }
        // if (driver.rightTrigger().getAsBoolean()) {
        //     swerveSubsystem.setTeleopVelocityCoefficient(0.2);
        // } else {
        //     swerveSubsystem.setTeleopVelocityCoefficient(1.0);
        // }

        // if (climbSubsystem.getHasCage()) {
        //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_CLIMB_AUTOMATED);
        //     if (armSubsystem.getCurrentShoulderPosition().getDegrees() < 0.0) {
        //         hasArmReachedIntermediateClimbPosition = true;
        //     }
        //     if (hasArmReachedIntermediateClimbPosition) {
        //         climbSubsystem.setDesiredCarriagePosition(Units.inchesToMeters(0.0));
        //         swerveSubsystem.setTeleopVelocityCoefficient(0.0);
        //         armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.CLIMB_LOCK);
        //     } else {
        //         armSubsystem.setWantedState(
        //                 ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.CLIMB_INTERMEDIATE_POSE);
        //         climbSubsystem.setIntakeAndMoveState(
        //                 Constants.ClimberConstants.INTAKE_MOTOR_VOLTAGE, Units.inchesToMeters(0.0));
        //     }
        // } else {
        //     ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_CLIMB_ALIGN);
        //     armSubsystem.setWantedState(ArmSubsystem.WantedState.MOVE_TO_POSITION, ArmPoseConstants.CLIMB_COLLECT);
        //     climbSubsystem.setDesiredCarriagePosition(Constants.ClimberConstants.CLIMBER_CARRIAGE_INTAKE_POSITION);
        //     climbSubsystem.setWantedState(ClimbSubsystem.WantedState.INTAKE);
        // }
    }

    private void manualClimb() {
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.RETRACT);
        swerveSubsystem.setTeleopVelocityCoefficient(0.2);
        if (operator.rightBumper().getAsBoolean()) {
            climbSubsystem.setWantedState(ClimbSubsystem.WantedState.CLIMB_EXTEND_MANUAL);
        } else if (operator.rightTrigger().getAsBoolean()) {
            climbSubsystem.setWantedState(ClimbSubsystem.WantedState.CLIMB_RETRACT_MANUAL);
        } else {
            climbSubsystem.setWantedState(ClimbSubsystem.WantedState.OFF);
        }
    }
    

    public boolean isReadyToScoreInAutoPeriod() {
        return shooterSubsystem.isReadyToShoot() && swerveSubsystem.isAtEndOfChoreoTrajectoryOrDriveToPoint();
    }

    public boolean isReadyToScoreInTeleopPeriod() {
        return swerveSubsystem.isAtDriveToPointSetpoint()
                && swerveSubsystem.isAtDesiredRotation(Units.degreesToRadians(Constants.SuperstructureConstants.DRIVE_TO_POINT_SCORE_TELEOP_ROTATION_TOLERANCE_DEGREES))
                && shooterSubsystem.isReadyToShoot();
    }

    // public boolean driveToScoringPoseAndReturnIfObservationIsPresent(
    //         boolean isScoringL4OverTheBackAndArmIsNotAtPose,
    //         boolean isScoringReefCoral) {
    //     return driveToScoringPoseAndReturnIfObservationIsPresent(
    //             isScoringL4OverTheBackAndArmIsNotAtPose, isScoringReefCoral, false);
    // }

    // public boolean driveToScoringPoseAndReturnIfObservationIsPresent() {
    //     return driveToScoringPoseAndReturnIfObservationIsPresent(false, true, false);
    // }

    // public boolean driveToScoringPoseAndReturnIfObservationIsPresent(
    //         boolean isScoringL4OverTheBackAndArmIsNotAtPose,
    //         boolean isScoringReefCoral,
    //         boolean isScoringBase) {
    //     var observationToBeUsed = getValidTagObservationForCoralScoring();
    //     if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.POSE) {
    //         if (observationToBeUsed.isPresent()) {
    //             var observation = observationToBeUsed.get();
    //             swerveSubsystem.resetTranslation(observation.robotPoseFromCamera().pose());
    //         }

    //         ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_OFF);

    //         Pose2d desiredPoseToDriveTo = isScoringReefCoral
    //                 ? FieldConstants.getDesiredFinalScoringPoseForCoral(
    //                         RobotState.getInstance().getClosestTagId(), scoringSide, scoringDirection)
    //                 : FieldConstants.getDesiredPointToDriveToForL1Scoring(
    //                         RobotState.getInstance().getClosestTagId(), isScoringBase, scoringSide, scoringDirection);

    //         if (isScoringL4OverTheBackAndArmIsNotAtPose
    //                 || !swerveSubsystem.isAtDesiredRotation(Units.degreesToRadians(5.0))) {
    //             desiredPoseToDriveTo = new Pose2d(
    //                     desiredPoseToDriveTo
    //                             .getTranslation()
    //                             .plus(new Translation2d(
    //                                     Units.inchesToMeters(6.0),
    //                                     FieldConstants.getTagPose(
    //                                                     RobotState.getInstance().getClosestTagId())
    //                                             .getRotation()
    //                                             .toRotation2d())),
    //                     desiredPoseToDriveTo.getRotation());
    //             swerveSubsystem.setDesiredPoseForDriveToPointWithMaximumAngularVelocity(desiredPoseToDriveTo, 3.0);
    //             Logger.recordOutput("Superstructure/DesiredPointToDriveTo", desiredPoseToDriveTo);
    //             return true;
    //         } else {
    //             swerveSubsystem.setDesiredPoseForDriveToPointWithMaximumAngularVelocity(desiredPoseToDriveTo, 3.0);
    //             hasDriveToPointSetPointBeenSet = true;
    //             Logger.recordOutput("Superstructure/DesiredPointToDriveTo", desiredPoseToDriveTo);
    //             return true;
    //         }
    //     } else {
    //         if (observationToBeUsed.isPresent()) {
    //             ledSubsystem.setWantedAction(LEDSubsystem.WantedState.DISPLAY_OFF);
    //             var observation = observationToBeUsed.get();
    //             swerveSubsystem.resetTranslation(observation.robotPoseFromCamera().pose());

    //             Pose2d desiredPoseToDriveTo = isScoringReefCoral
    //                     ? FieldConstants.getDesiredFinalScoringPoseForCoral(
    //                             RobotState.getInstance().getClosestTagId(), scoringSide, scoringDirection)
    //                     : FieldConstants.getDesiredPointToDriveToForL1Scoring(
    //                             RobotState.getInstance().getClosestTagId(),
    //                             isScoringBase,
    //                             scoringSide,
    //                             scoringDirection);

    //             Logger.recordOutput("Superstructure/DesiredPointToDriveTo", desiredPoseToDriveTo);
    //             if (isScoringL4OverTheBackAndArmIsNotAtPose
    //                     || !swerveSubsystem.isAtDesiredRotation(Units.degreesToRadians(5.0))) {
    //                 desiredPoseToDriveTo = new Pose2d(
    //                         desiredPoseToDriveTo
    //                                 .getTranslation()
    //                                 .plus(new Translation2d(
    //                                         Units.inchesToMeters(6.0),
    //                                         FieldConstants.getTagPose(observation.tagId())
    //                                                 .getRotation()
    //                                                 .toRotation2d())),
    //                         desiredPoseToDriveTo.getRotation());
    //                 swerveSubsystem.setDesiredPoseForDriveToPointWithMaximumAngularVelocity(desiredPoseToDriveTo, 3.0);
    //                 Logger.recordOutput("Superstructure/DesiredPointToDriveTo", desiredPoseToDriveTo);
    //                 return true;
    //             } else {
    //                 swerveSubsystem.setDesiredPoseForDriveToPointWithMaximumAngularVelocity(desiredPoseToDriveTo, 3.0);
    //                 hasDriveToPointSetPointBeenSet = true;
    //                 Logger.recordOutput("Superstructure/DesiredPointToDriveTo", desiredPoseToDriveTo);
    //                 return true;
    //             }
    //         } else if (!hasDriveToPointSetPointBeenSet) {
    //             ledSubsystem.setWantedAction(LEDSubsystem.WantedState.TAG_NOT_SEEN);
    //             if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.ROTATION) {
    //                 swerveSubsystem.setTargetRotation(RobotState.getInstance().getClosest90Degrees());
    //             } else if (reefSelectionMethod == Constants.SuperstructureConstants.ReefSelectionMethod.POSE) {
    //                 swerveSubsystem.setTargetRotation(RobotState.getInstance()
    //                         .getClosestRotationToFaceNearestReefFace()
    //                         .getFirst());
    //             }
    //             return false;
    //         } else {
    //             return false;
    //         }
    //     }
    // }

    public Optional<AprilTagObservation> getValidTagObservationForFuelScoring() {
        Optional<AprilTagObservation> observationToBeUsed = Optional.empty();

        var desiredId = RobotState.getInstance().getClosestTagId();
        for (var observation : RobotState.getInstance().getAprilTagObservations()) {
            if (observation.tagId() == desiredId) {
                // TODO: Check if the observation is from a valid camera location
                observationToBeUsed = Optional.of(observation);
            }
        }

        Logger.recordOutput(
                "Superstructure/AprilTagObservationToBeUsed/isPresent", observationToBeUsed.isPresent());
        if (observationToBeUsed.isPresent()) {
            Logger.recordOutput(
                    "Superstructure/AprilTagObservationToBeUsed/robotPoseFromCamera",
                    observationToBeUsed.get().robotPoseFromCamera().pose());
            Logger.recordOutput(
                    "Superstructure/AprilTagObservationToBeUsed/location",
                    observationToBeUsed.get().location());
            Logger.recordOutput(
                    "Superstructure/AprilTagObservationToBeUsed/tagId",
                    observationToBeUsed.get().tagId());
            Logger.recordOutput(
                    "Superstructure/AprilTagObservationToBeUsed/cameraName",
                    observationToBeUsed.get().cameraName());
        }
        return observationToBeUsed;
    }

    public boolean hasFuel() {
        return intakeSubsystem.hasFuel();
    }

    public boolean hasHomeButtonBeenPressed() {
        // return toggleInputs.isHomeButtonPressed;
        return false;
    }

    public boolean hasSwitchValueChanged() {
        // return pastSwitchValue != toggleInputs.switchValue;
        return false;
    }

    public NeutralModeValue getNeutralMode() {
        // return toggleInputs.switchValue;
        return NeutralModeValue.Brake;
    }

    public void setWantedSuperState(WantedSuperState superState) {
        this.wantedSuperState = superState;
    }

    public Command setStateCommand(WantedSuperState superState) {
        return setStateCommand(superState, false);
    }

    public Command setStateCommand(WantedSuperState superState, boolean runIfClimbDeployed) {
        Command commandToReturn = new InstantCommand(() -> setWantedSuperState(superState));
        if (!runIfClimbDeployed) {
            commandToReturn = commandToReturn.onlyIf(() -> !CLIMB_STATES.contains(currentSuperState));
        }
        return commandToReturn;
    }

    public Command configureButtonBinding(
            WantedSuperState hasPieceCondition,
            WantedSuperState noPieceCondition,
            WantedSuperState manualOverrideCondition) {
        return Commands.either(
                Commands.either(
                        setStateCommand(hasPieceCondition),
                        setStateCommand(noPieceCondition),
                        intakeSubsystem::hasFuel),
                setStateCommand(manualOverrideCondition),
                () -> isManualOverride);
    }

    public void toggleManualOverride() {
        isManualOverride = !isManualOverride;
    }

    public void toggleHasPoseBeenSetForPrematch(boolean hasPoseBeenResetPrematch) {
        this.hasPoseBeenResetPrematch = hasPoseBeenResetPrematch;
    }

    public void setIsExternalCommandAllowedToAccessLEDs(boolean isExternalCommandAllowedToAccessLEDs) {
        this.allowExternalCommandToAccessLEDS = isExternalCommandAllowedToAccessLEDs;
    }
}
