package org.ckrobotics.robot.subsystems.shooter_template;

import java.util.function.Supplier;

import org.ckrobotics.robot.constants.FieldConstants;
import org.ckrobotics.robot.subsystems.shooter_template.indexer.IndexerIO;
import org.ckrobotics.robot.subsystems.shooter_template.indexer.IndexerIOInputsAutoLogged;
import org.ckrobotics.robot.subsystems.shooter_template.indexer.IndexerIO;
import org.ckrobotics.robot.subsystems.shooter_template.shooter.ShooterIO;
import org.ckrobotics.robot.subsystems.shooter_template.shooter.ShooterIOInputsAutoLogged;
import org.ckrobotics.robot.subsystems.shooter_template.spindexer.SpindexerIO;
import org.ckrobotics.robot.subsystems.shooter_template.spindexer.SpindexerIOInputsAutoLogged;
import org.ckrobotics.robot.util.external.FuelSim;
import org.ironmaple.simulation.IntakeSimulation;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.unicore.lib.util.SubsystemDataProcessor;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import lombok.Getter;
import lombok.NoArgsConstructor;

public class ShooterSubsystem extends SubsystemBase {
    // private final SpindexerIO spindexerIO;
    private final IndexerIO indexerIO;
    private ShooterIO shooterIO = new ShooterIO() {};
    private final ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();
    private final SpindexerIOInputsAutoLogged spindexerInputs = new SpindexerIOInputsAutoLogged();
    private final IndexerIOInputsAutoLogged indexerInputs = new IndexerIOInputsAutoLogged();

    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> chassisSpeedSupplier;

    // sysid routine for shooter RPM tuning
    private final SysIdRoutine sysIdRoutine = 
            new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(0.3).per(Second),
                        Volts.of(0.6),
                        Seconds.of(4),
                        (state) -> SignalLogger.writeString("SysIDState", state.toString())
                    ),
                    new SysIdRoutine.Mechanism(
                        (volts) -> shooterIO.setTurretVoltage(volts.in(Volts)),
                        null,
                        this
                    )
                );

    private double shooterTargetSpeedRPM;
    private double pitchTargetAngleRadians;
    private double turretTargetAngleRadians;
    private double turretTargetSpeedRadiansPerSecond;

    private Timer shootTimer = new Timer();
    private boolean spinupDone = false;
    private final AimingHealthDiagnostics aimingHealthDiagnostics = new AimingHealthDiagnostics();

    private boolean rejectFuelOverride = false;
    private boolean isPassingToAllianceZoneRight = false;
    private boolean turretAimingReady = false;

    // Jam detection and handling
    public boolean isTriggerJammed = false;
    private int jamDetectionLoops = 0;
    private int unjamLoops = 0;

    // Simulation-related
    private Notifier simNotifier = null;
    private FuelSim fuelSim;
    private IntakeSimulation intakeSim;
    private double previousShotTime = 0.0;

    private final LoggedNetworkNumber tuningTargetShooterRPM = new LoggedNetworkNumber("/Tuning/TargetShooterRPM", ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TRENCH.shooterRPM());
    private final LoggedNetworkNumber tuningTargetPitchDegrees = new LoggedNetworkNumber("/Tuning/TargetPitchDegrees", ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TRENCH.pitchDegrees());
    private final LoggedNetworkNumber tuningTargetTurretDegrees = new LoggedNetworkNumber("/Tuning/TargetTurretDegrees", ShooterSubsystemConstants.TURRET_HOME_RADIANS);

    private final LoggedNetworkNumber tuningShooterRPMCompensation = new LoggedNetworkNumber("/Tuning/ShooterRPMCompensation", 0.0);
    private final LoggedNetworkNumber tuningShooterRadialDistanceCompensation = new LoggedNetworkNumber("/Tuning/ShooterRadialDistanceCompensation", 0.0);


    // TODO (Winston): Finish health checker for AIM system
    @Getter
    @NoArgsConstructor
    public class AimingHealthDiagnostics {
        public enum AimingHealthStatus {
            INIT,
            ALIVE,
            DEAD
        }

        private static final double TIMEOUT_SECONDS = 5.0;

        private AimingHealthStatus status = AimingHealthStatus.DEAD;
        private Timer timeoutTimer = new Timer();
        // Placeholder for any diagnostic information related to aiming health
        // For example, you could include fields like:
        // - boolean isTargetVisible;
        // - double distanceToTarget;
        // - double angleToTarget;
        // - String errorMessage;

        public void start() {
            status = AimingHealthStatus.INIT;
            this.timeoutTimer.reset();
            this.timeoutTimer.start();
        }

        public void update() {
            // Placeholder logic for updating aiming health status
        }
    }

    public ShooterSubsystem(IndexerIO indexerIO, ShooterIO shooterIO, Supplier<Pose2d> poseSupplier, Supplier<ChassisSpeeds> chassisSpeedSupplier) {
        this.indexerIO = indexerIO;
        this.shooterIO = shooterIO;
        this.poseSupplier = poseSupplier;
        this.chassisSpeedSupplier = chassisSpeedSupplier;

        // Initialize shooter to known state on boot
        shooterIO.resetPitchElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.PITCH_ELEVATION_HOME_RADIANS));
        shooterIO.resetTurretAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS));

        SubsystemDataProcessor.createAndStartSubsystemDataProcessor(
                () -> {
                        synchronized (shooterInputs) {
                            // synchronized (spindexerInputs) {
                                synchronized (indexerInputs) {
                                    shooterIO.updateInputs(shooterInputs);
                                    // spindexerIO.updateInputs(spindexerInputs);
                                    indexerIO.updateInputs(indexerInputs);
                                }
                            // }
                        }
                    },
                    shooterIO, indexerIO);

        if (LoggedRobot.isSimulation() && simNotifier == null) {
            simNotifier = new Notifier(() -> {
                synchronized (shooterInputs) {
                    // synchronized (spindexerInputs) {
                        synchronized (indexerInputs) {
                            shooterIO.updateSimState();
                            // spindexerIO.updateSimState();
                            indexerIO.updateSimState();
                        }
                    // }
                }
            });
            simNotifier.startPeriodic(ShooterSubsystemConstants.UPDATE_SIM_INTERVAL_SEC);
        }

        // Start aiming diagnostics
        aimingHealthDiagnostics.start();
    }

    public Command shooterSysIDQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
    }

    public Command shooterSysIDDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
    }

    // TODO (Winston): Remove TEMPORARY states once we have the actual wanted states implemented
    public enum WantedState {
        AIM_HUB,
        AIM_HUB_AND_SCORE,
        AIM_ALLIANCE_ZONE_AND_PASS,
        AIM_ALLIANCE_ZONE_CENTER_AND_PASS, // Use arbitrary targets to pass
        SCORE_HUB_FRONT,        // Fixed-point shooting for front of hub
        SCORE_TOWER,            // Fixed-point shooting for tower
        SCORE_DEPOT,            // Fixed-point shooting for depot
        SCORE_OUTPOST,          // Fixed-point shooting for outpost
        SCORE_TRENCH,           // Fixed-point shooting for trench
        REJECT_FUEL,
        REJECT_FUEL_AUTO,
        HOME,                   // TODO (Winston): Reconsider HOMING process
        DEBUG_SCORE,
        TEST_TURRET_ROT_RIGHT,
        TEST_TURRET_ROT_LEFT,
        TEST_PITCH_UP,
        TEST_PITCH_DOWN,
        OFF
    }

    private enum SystemState {
        AIMING_HUB,
        AIMING_HUB_AND_SCORING,
        AIMING_ALLIANCE_ZONE_AND_PASSING,
        AIMING_ALLIANCE_ZONE_CENTER_AND_PASSING,
        SCORING_HUB_FRONT,
        SCORING_TOWER,
        SCORING_DEPOT,
        SCORING_OUTPOST,
        SCORING_TRENCH,
        REJECTING_FUEL,
        REJECTING_FUEL_AUTO,
        HOMING,
        DEBUGGING_SCORE,
        TESTING_TURRET_ROT_RIGHT,
        TESTING_TURRET_ROT_LEFT,
        TESTING_PITCH_UP,
        TESTING_PITCH_DOWN,
        OFF
    }

    private WantedState wantedState = WantedState.OFF;
    private WantedState previousWantedState = WantedState.OFF;
    private SystemState systemState = SystemState.OFF;

    @Override
    public void periodic() {
        synchronized (shooterInputs) {
            // synchronized (spindexerInputs) {
                synchronized (indexerInputs) {
                    Logger.processInputs("Subsystems/Shooter", shooterInputs);
                    // Logger.processInputs("Subsystems/Shooter/Spindexer", spindexerInputs);
                    Logger.processInputs("Subsystems/Shooter/Indexer", indexerInputs);

                    aimingHealthDiagnostics.update();
                    updateJamStatus();

                    systemState = handleStateTransition();

                    applyState();
                    this.previousWantedState = this.wantedState;
                    Logger.recordOutput("Subsystems/Shooter/SystemState", systemState);
                    Logger.recordOutput("Subsystems/Shooter/WantedState", wantedState);
                    Logger.recordOutput("Subsystems/Shooter/ShooterBasePose3d", getShooterBasePose3d());
                    Logger.recordOutput("Subsystems/Shooter/ShooterHoodPose3d", getShooterHoodPose3d());
                }
            // }
        }
    }

    @Override
    public void simulationPeriodic() {
        if (fuelSim != null) {
            // Update the fuel simulation
            fuelSim.updateSim();

            if (shootTimer.hasElapsed(previousShotTime + 0.15)) {
                previousShotTime = shootTimer.get();
                launchFuel(
                    MetersPerSecond.of(ShooterSubsystemConstants.getShootVelocityFromRPM(shooterTargetSpeedRPM, ShooterSubsystemConstants.USE_SETPOINTS_FOR_FUEL_SIM ? pitchTargetAngleRadians : shooterInputs.pitchElevationAngleRad)),
                    Radians.of(ShooterSubsystemConstants.USE_SETPOINTS_FOR_FUEL_SIM ? pitchTargetAngleRadians : shooterInputs.pitchElevationAngleRad),
                    Radians.of(ShooterSubsystemConstants.USE_SETPOINTS_FOR_FUEL_SIM ? turretTargetAngleRadians : shooterInputs.turretAngleRad)
                );
            }
        }
    }

    public void registerSimulation(IntakeSimulation intakeSim,
                                   Supplier<Pose2d> poseSupplier,
                                   Supplier<ChassisSpeeds> fieldSpeedsSupplier) {
        this.intakeSim = intakeSim;
        fuelSim = new FuelSim();
        fuelSim.registerRobotTrivial(poseSupplier, fieldSpeedsSupplier);
        fuelSim.enableAirResistance();
        fuelSim.start();
    }

    public FuelSim getFuelSim() {
        return fuelSim;
    }

    // TODO (Winston): launching logic for sim for now, considering combine with actual launching logic
    private void launchFuel(LinearVelocity launchVelocity, Angle hoodAngle, Angle turretYaw) {
        if (intakeSim != null && intakeSim.obtainGamePieceFromIntake()) {
                fuelSim.launchFuel(launchVelocity, hoodAngle, turretYaw, getShootFramePose3d().getTranslation());
        }
    }

    private SystemState handleStateTransition() {
        // State Checker Logic
        // Waiting logic to make sure flywheel sped up before fuel is ejected
        if (wantedState != WantedState.AIM_HUB 
            && wantedState != WantedState.REJECT_FUEL
            && wantedState != WantedState.HOME
            && wantedState != WantedState.OFF) {
            if (this.previousWantedState != wantedState) {
                // Start timer when we first enter a shooting state
                shootTimer.start();
            }
        } else {
            shootTimer.stop();
            shootTimer.reset();
            previousShotTime = 0.0;
            spinupDone = false;
        }
        spinupDone = shootTimer.hasElapsed(ShooterSubsystemConstants.SPINUP_WAIT_TIME_SECONDS);

        return switch (wantedState) {
            case AIM_HUB: {
                yield SystemState.AIMING_HUB;
            }
            case AIM_HUB_AND_SCORE: {
                // yield rejectFuelOverride || isTriggerJammed ? SystemState.REJECTING_FUEL : SystemState.AIMING_HUB_AND_SCORING;
                if (rejectFuelOverride) {
                    yield SystemState.REJECTING_FUEL;
                } else if (isTriggerJammed) {
                    yield SystemState.REJECTING_FUEL_AUTO;
                } else {
                    yield SystemState.AIMING_HUB_AND_SCORING;
                }
            }
            case AIM_ALLIANCE_ZONE_AND_PASS: {
                yield rejectFuelOverride || isTriggerJammed ? SystemState.REJECTING_FUEL : SystemState.AIMING_ALLIANCE_ZONE_AND_PASSING;
            }
            case AIM_ALLIANCE_ZONE_CENTER_AND_PASS: {
                // yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.AIMING_ALLIANCE_ZONE_CENTER_AND_PASSING;
                if (rejectFuelOverride) {
                    yield SystemState.REJECTING_FUEL;
                } else if (isTriggerJammed) {
                    yield SystemState.REJECTING_FUEL_AUTO;
                } else {
                    yield SystemState.AIMING_ALLIANCE_ZONE_CENTER_AND_PASSING;
                }
            }
            case SCORE_HUB_FRONT: {
                yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.SCORING_HUB_FRONT;
            }
            case SCORE_TOWER: {
                yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.SCORING_TOWER;
            }
            case SCORE_DEPOT: {
                yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.SCORING_DEPOT;
            }
            case SCORE_OUTPOST: {
                yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.SCORING_OUTPOST;
            }
            case SCORE_TRENCH: {
                yield rejectFuelOverride ? SystemState.REJECTING_FUEL : SystemState.SCORING_TRENCH;
            }
            case REJECT_FUEL: {
                yield SystemState.REJECTING_FUEL;
            }
            case DEBUG_SCORE: {
                yield SystemState.DEBUGGING_SCORE;
            }
            case TEST_TURRET_ROT_RIGHT: {
                yield SystemState.TESTING_TURRET_ROT_RIGHT;
            }
            case TEST_TURRET_ROT_LEFT: {
                yield SystemState.TESTING_TURRET_ROT_LEFT;
            }
            case TEST_PITCH_UP: {
                yield SystemState.TESTING_PITCH_UP;
            }
            case TEST_PITCH_DOWN: {
                yield SystemState.TESTING_PITCH_DOWN;
            }
            case HOME: {
                // shooterIO.resetPitchElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS));
                // shooterIO.resetTurretAngle(Rotation2d.kZero);
                yield SystemState.HOMING;
            }
            default: {
                yield SystemState.OFF;
            }
        };
    }

    private void applyState() {
        Pose2d robotPose = poseSupplier.get();
        ChassisSpeeds RobotRelativeChassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(chassisSpeedSupplier.get(), robotPose.getRotation());

        // Default target pose is the hub center, and will be changed for different states if necessary 
        var fieldRelativeTargetPose = new Pose2d();

        var robotRelativeShooterBaseTransform = new Transform2d(getShooterBasePose3d().getTranslation().toTranslation2d(),
                getShooterBasePose3d().getRotation().toRotation2d());

        var fieldRelativeShooterBasePose = robotPose.plus(robotRelativeShooterBaseTransform);
        var targetRelativeShooterBasePose = new Pose2d();

        // Default shooter target values, will be changed for different states if necessary
        double radialDistance = 0.0;
        var shooterBaseRelativeRobotTransform = robotRelativeShooterBaseTransform.inverse();
        var effectiveChassisSpeedsAtShooterBase =
            new ChassisSpeeds(
                RobotRelativeChassisSpeeds.vxMetersPerSecond * shooterBaseRelativeRobotTransform.getRotation().getCos()
                    - RobotRelativeChassisSpeeds.vyMetersPerSecond * shooterBaseRelativeRobotTransform.getRotation().getSin()
                    - shooterBaseRelativeRobotTransform.getTranslation().getY() * RobotRelativeChassisSpeeds.omegaRadiansPerSecond,
                RobotRelativeChassisSpeeds.vxMetersPerSecond * shooterBaseRelativeRobotTransform.getRotation().getSin()
                    + RobotRelativeChassisSpeeds.vyMetersPerSecond * shooterBaseRelativeRobotTransform.getRotation().getCos()
                    + shooterBaseRelativeRobotTransform.getTranslation().getX() * RobotRelativeChassisSpeeds.omegaRadiansPerSecond,
                RobotRelativeChassisSpeeds.omegaRadiansPerSecond
            );
        Translation2d targetRelativeChassisLinearVelocity = new Translation2d();
        double radialVelocity = 0.0;
        double tangentialVelocity = 0.0;
        Translation3d shotVector = new Translation3d();
        var shotVectorComponents = ShooterSubsystemConstants.calculateShotVectorComponentsFromShotVector(shotVector, turretTargetAngleRadians);

        Logger.recordOutput("Subsystems/Shooter/ShooterCenter", fieldRelativeShooterBasePose.getTranslation());

        boolean isPitchDown = shooterInputs.pitchElevationAngleRad > Units.degreesToRadians(65.0);
        Logger.recordOutput("isPitchDown", isPitchDown);
        Logger.recordOutput("isTriggerJammed", isTriggerJammed);
        switch (systemState) {
            case AIMING_HUB:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target

                shooterIO.setShooterTargetSpeedRadPerSec(0.0);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.PITCH_ELEVATION_HOME_RADIANS), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        Rotation2d.fromRadians(turretTargetAngleRadians),
                        RadiansPerSecond.of(turretTargetSpeedRadiansPerSecond),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                // spindexerIO.setSpindexerVoltage(0.0);
                indexerIO.setHorizontalConveyVoltage(0.0);
                indexerIO.setVerticalConveyVoltage(0.0);
                shooterIO.setTriggerVoltage(0.0);

                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case AIMING_HUB_AND_SCORING:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm() - 0.5 + tuningShooterRadialDistanceCompensation.get();
                targetRelativeChassisLinearVelocity =
                        new Translation2d(effectiveChassisSpeedsAtShooterBase.vxMetersPerSecond, effectiveChassisSpeedsAtShooterBase.vyMetersPerSecond)
                            .rotateBy(targetRelativeShooterBasePose.getRotation().unaryMinus());
                radialVelocity = targetRelativeChassisLinearVelocity.getX();
                tangentialVelocity = targetRelativeChassisLinearVelocity.getY();

                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                Logger.recordOutput("Subsystems/Shooter/RadialVelocity", radialVelocity);
                Logger.recordOutput("Subsystems/Shooter/TangentialVelocity", tangentialVelocity);

                shooterTargetSpeedRPM = ShooterSubsystemConstants.calculateOptimalShooterRPM(radialDistance, radialVelocity, ShooterSubsystemConstants.AIMING_SHOOTER_VELOCITY_RPM_COEFFS);
                pitchTargetAngleRadians = Units.degreesToRadians(ShooterSubsystemConstants.calculateOptimalPitchAngleDegrees(radialDistance, radialVelocity, ShooterSubsystemConstants.AIMING_SHOOTER_ANGLE_DEG_COEFFS));

                shotVector = ShooterSubsystemConstants.calculateShootOnTheMoveShotVector(shooterTargetSpeedRPM, pitchTargetAngleRadians, tangentialVelocity);

                // not considering for velocity increase when shooting on the move
                shotVectorComponents = ShooterSubsystemConstants.calculateShotVectorComponentsFromShotVector(shotVector, turretTargetAngleRadians);
                // shooterTargetSpeedRPM = shotVectorComponents.rpm();
                pitchTargetAngleRadians = shotVectorComponents.pitchElevationRadians();
                turretTargetAngleRadians = shotVectorComponents.turretAngleRadians();

                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(shooterTargetSpeedRPM - 50 +  tuningShooterRPMCompensation.get())); 
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(pitchTargetAngleRadians), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        Rotation2d.fromRadians(turretTargetAngleRadians),
                        RadiansPerSecond.of(turretTargetSpeedRadiansPerSecond),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                turretAimingReady = radialDistance * Math.abs(MathUtil.angleModulus(shooterInputs.turretAngleRad - turretTargetAngleRadians)) <= ShooterSubsystemConstants.AimingTolerances.TURRET_AIMING_TOLERANCE_METERS
                        && shooterInputs.turretAngularSpeedRadPerSec <= ShooterSubsystemConstants.AimingTolerances.TURRET_AIMING_THRESHOLD_RADIANS_PER_SECOND;
                if (spinupDone && turretAimingReady) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }
                break;
            case AIMING_ALLIANCE_ZONE_AND_PASSING:
                shooterIO.setShooterVoltage(ShooterSubsystemConstants.getPassingVoltage(robotPose.getX()));
                // For passing, we want to keep the shooter hood at a low angle since we're just trying to get the fuel over the alliance wall, not shoot for radialDistance or height
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MIN_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        Rotation2d.fromRadians(
                                robotPose.getRotation()
                                        .unaryMinus()
                                        .plus(FieldConstants.isBlueAlliance() ? Rotation2d.kPi : Rotation2d.kZero)
                                        .getRadians()),
                        RadiansPerSecond.of(turretTargetSpeedRadiansPerSecond),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                // Stop shooting when robot blocked by hub
                boolean isPassingAvailable = spinupDone 
                        && (Math.min(FieldConstants.Hub.getLeftFace().getY(), FieldConstants.Hub.getRightFace().getY()) - robotPose.getY() >= ShooterSubsystemConstants.PASSING_TOLERANCE
                        ||  robotPose.getY() - Math.max(FieldConstants.Hub.getLeftFace().getY(), FieldConstants.Hub.getRightFace().getY()) >= ShooterSubsystemConstants.PASSING_TOLERANCE);
                boolean turretPassingReady = Math.abs(shooterInputs.turretAngleRad - 
                                robotPose.getRotation()
                                        .unaryMinus()
                                        .plus(FieldConstants.isBlueAlliance() ? Rotation2d.kPi : Rotation2d.kZero)
                                        .getRadians()) <= ShooterSubsystemConstants.AimingTolerances.TURRET_PASSING_TOLERANCE_RADIANS;
                if (isPassingAvailable && turretPassingReady) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_PASSING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_PASSING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_PASSING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                }
                Logger.recordOutput("Subsystems/Shooter/isPassingAvailable", isPassingAvailable);
                break;  
            case AIMING_ALLIANCE_ZONE_CENTER_AND_PASSING:
                boolean isPassingCenterAvailable;
                boolean isBlueAlliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue;

                if(isBlueAlliance) {
                    if (robotPose.getY() < ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getLeftPassingLineCoefficients())
                            && robotPose.getY() > ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getRightPassingLineCoefficients())) {
                        isPassingCenterAvailable = false;
                    } else if (robotPose.getY() < ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getLeftPassingLineCoefficients())) {
                        isPassingToAllianceZoneRight = true;
                        isPassingCenterAvailable = true;
                    } else if (robotPose.getY() > ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getRightPassingLineCoefficients())) {
                        isPassingToAllianceZoneRight = false;
                        isPassingCenterAvailable = true;
                    } else {
                        isPassingCenterAvailable = true;
                    }
                } else {
                    if (robotPose.getY() > ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getLeftPassingLineCoefficients())
                            && robotPose.getY() < ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getRightPassingLineCoefficients())) {
                        isPassingCenterAvailable = false;
                    } else if (robotPose.getY() > ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getLeftPassingLineCoefficients())) {
                        isPassingToAllianceZoneRight = true;
                        isPassingCenterAvailable = true;
                    } else if (robotPose.getY() < ShooterSubsystemConstants.getYFromLineCoefficients(robotPose.getX(), ShooterSubsystemConstants.getRightPassingLineCoefficients())) {
                        isPassingToAllianceZoneRight = false;
                        isPassingCenterAvailable = true;
                    } else {
                        isPassingCenterAvailable = true;
                    }
                }
                
                if (isPassingToAllianceZoneRight) {
                    fieldRelativeTargetPose = isBlueAlliance ? new Pose2d(ShooterSubsystemConstants.BLUE_RIGHT_PASSING_SETPOINT,
                                                                ShooterSubsystemConstants.BLUE_RIGHT_PASSING_SETPOINT.minus(robotPose.getTranslation()).getAngle())
                                                                : new Pose2d(ShooterSubsystemConstants.RED_RIGHT_PASSING_SETPOINT,
                                                                ShooterSubsystemConstants.RED_RIGHT_PASSING_SETPOINT.minus(robotPose.getTranslation()).getAngle());
                } else {
                    fieldRelativeTargetPose = isBlueAlliance ? new Pose2d(ShooterSubsystemConstants.BLUE_LEFT_PASSING_SETPOINT,
                                                                ShooterSubsystemConstants.BLUE_LEFT_PASSING_SETPOINT.minus(robotPose.getTranslation()).getAngle())
                                                                : new Pose2d(ShooterSubsystemConstants.RED_LEFT_PASSING_SETPOINT,
                                                                ShooterSubsystemConstants.RED_LEFT_PASSING_SETPOINT.minus(robotPose.getTranslation()).getAngle());
                }
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                targetRelativeChassisLinearVelocity =
                        new Translation2d(effectiveChassisSpeedsAtShooterBase.vxMetersPerSecond, effectiveChassisSpeedsAtShooterBase.vyMetersPerSecond)
                            .rotateBy(targetRelativeShooterBasePose.getRotation().unaryMinus());
                radialVelocity = targetRelativeChassisLinearVelocity.getX();
                tangentialVelocity = targetRelativeChassisLinearVelocity.getY();

                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                Logger.recordOutput("Subsystems/Shooter/RadialVelocity", radialVelocity);
                Logger.recordOutput("Subsystems/Shooter/TangentialVelocity", tangentialVelocity);

                shooterTargetSpeedRPM = ShooterSubsystemConstants.calculateOptimalShooterRPM(radialDistance, radialVelocity, ShooterSubsystemConstants.PASSING_SHOOTER_VELOCITY_RPM_COEFFS);
                pitchTargetAngleRadians = Units.degreesToRadians(ShooterSubsystemConstants.calculateOptimalPitchAngleDegrees(radialDistance, radialVelocity, ShooterSubsystemConstants.PASSING_SHOOTER_ANGLE_DEG_COEFFS));

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target

                shotVector = ShooterSubsystemConstants.calculateShootOnTheMoveShotVector(shooterTargetSpeedRPM, pitchTargetAngleRadians, tangentialVelocity);

                shotVectorComponents = ShooterSubsystemConstants.calculateShotVectorComponentsFromShotVector(shotVector, turretTargetAngleRadians);
                shooterTargetSpeedRPM = shotVectorComponents.rpm();
                pitchTargetAngleRadians = shotVectorComponents.pitchElevationRadians();
                turretTargetAngleRadians = shotVectorComponents.turretAngleRadians();

                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(shooterTargetSpeedRPM));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(pitchTargetAngleRadians), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        Rotation2d.fromRadians(turretTargetAngleRadians),
                        RadiansPerSecond.of(turretTargetSpeedRadiansPerSecond),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));

                turretAimingReady = radialDistance * Math.abs(MathUtil.angleModulus(shooterInputs.turretAngleRad - turretTargetAngleRadians)) <= ShooterSubsystemConstants.AimingTolerances.TURRET_PASSING_TOLERANCE_METERS;
                if (spinupDone && turretAimingReady && isPassingCenterAvailable) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_PASSING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_PASSING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_PASSING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }
                Logger.recordOutput("Subsystems/Shooter/PassingTarget", fieldRelativeTargetPose);
                break;
            case SCORING_TRENCH:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target
                
                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TRENCH.shooterRPM()));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromDegrees(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TRENCH.pitchDegrees()), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        isAimingAlive() ? Rotation2d.fromRadians(turretTargetAngleRadians) : Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS),
                        RadiansPerSecond.zero(),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case SCORING_HUB_FRONT:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target
                
                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_HUB_FRONT.shooterRPM()));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromDegrees(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_HUB_FRONT.pitchDegrees()), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        isAimingAlive() ? Rotation2d.fromRadians(turretTargetAngleRadians) : Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS),
                        RadiansPerSecond.zero(),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case SCORING_DEPOT:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target
                
                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_DEPOT.shooterRPM()));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromDegrees(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_DEPOT.pitchDegrees()), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        isAimingAlive() ? Rotation2d.fromRadians(turretTargetAngleRadians) : Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS),
                        RadiansPerSecond.zero(),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case SCORING_OUTPOST:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target
                
                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_OUTPOST.shooterRPM()));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromDegrees(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_OUTPOST.pitchDegrees()), RadiansPerSecond.zero());
                // shooterIO.setTurretTargetAngle(
                //         isAimingAlive() ? Rotation2d.fromRadians(turretTargetAngleRadians) : Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS),
                //         RadiansPerSecond.zero(),
                //         Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                shooterIO.setTurretTargetAngle(
                        Rotation2d.fromRadians(turretTargetAngleRadians),
                        RadiansPerSecond.zero(),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case SCORING_TOWER:
                fieldRelativeTargetPose = new Pose2d(FieldConstants.Hub.getTopCenterPoint().toTranslation2d(),
                    FieldConstants.Hub.getTopCenterPoint().toTranslation2d().minus(robotPose.getTranslation()).getAngle());
                targetRelativeShooterBasePose = fieldRelativeShooterBasePose.relativeTo(fieldRelativeTargetPose);

                turretTargetAngleRadians = fieldRelativeTargetPose.getRotation().minus(robotPose.getRotation()).getRadians(); // Seeing turret needs to rotate additionally by the angle between the robot and the target
                turretTargetSpeedRadiansPerSecond = -(RobotRelativeChassisSpeeds.omegaRadiansPerSecond); // Compensate for robot rotation to keep turret aimed at target
                
                shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TOWER.shooterRPM()));
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromDegrees(ShooterSubsystemConstants.SHOOTER_SETPOINT_AT_TOWER.pitchDegrees()), RadiansPerSecond.zero());
                shooterIO.setTurretTargetAngle(
                        isAimingAlive() ? Rotation2d.fromRadians(turretTargetAngleRadians) : Rotation2d.fromRadians(ShooterSubsystemConstants.TURRET_HOME_RADIANS),
                        RadiansPerSecond.zero(),
                        Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }

                radialDistance = targetRelativeShooterBasePose.getTranslation().getNorm();
                Logger.recordOutput("Subsystems/Shooter/RadialDistanceFromTarget", radialDistance);
                break;
            case REJECTING_FUEL:
                // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_REJECT_VOLTAGE);
                indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_REJECT_VOLTAGE);
                indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_REJECT_VOLTAGE);
                shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_REJECT_VOLTAGE);
                shooterIO.setShooterVoltage(ShooterSubsystemConstants.SHOOTER_REJECT_VOLTAGE);
                break;
            case REJECTING_FUEL_AUTO:
                indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_REJECT_VOLTAGE);
                indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_REJECT_VOLTAGE);
                shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_REJECT_VOLTAGE);
                break;
            case DEBUGGING_SCORE:
                    shooterIO.setShooterTargetSpeedRadPerSec(Units.rotationsPerMinuteToRadiansPerSecond(tuningTargetShooterRPM.get()));  // Convert RPM to rad/sec
                    shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(Units.degreesToRadians(tuningTargetPitchDegrees.get())), RadiansPerSecond.zero());
                    shooterIO.setTurretTargetAngle(
                            Rotation2d.fromRadians(Units.degreesToRadians(tuningTargetTurretDegrees.get())),
                            RadiansPerSecond.zero(),
                            Rotation2d.fromRadians(shooterInputs.turretAngleRad));
                if (spinupDone) {
                    // spindexerIO.setSpindexerVoltage(ShooterSubsystemConstants.SPINDEXER_AIMING_VOLTAGE);
                    indexerIO.setHorizontalConveyVoltage(ShooterSubsystemConstants.HORIZONTAL_CONVEY_AIMING_VOLTAGE);
                    indexerIO.setVerticalConveyVoltage(ShooterSubsystemConstants.VERTICAL_CONVEY_AIMING_VOLTAGE);
                    shooterIO.setTriggerVoltage(ShooterSubsystemConstants.TRIGGER_VOLTAGE);
                } else {
                    // spindexerIO.setSpindexerVoltage(0.0);
                    indexerIO.setHorizontalConveyVoltage(0.0);
                    indexerIO.setVerticalConveyVoltage(0.0);
                    shooterIO.setTriggerVoltage(0.0);
                }
                break;
            case TESTING_TURRET_ROT_RIGHT:
                shooterIO.setTurretVoltage(ShooterSubsystemConstants.TURRET_TESTING_ROT_RIGHT_VOLTAGE);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                break;
            case TESTING_TURRET_ROT_LEFT:
                shooterIO.setTurretVoltage(ShooterSubsystemConstants.TURRET_TESTING_ROT_LEFT_VOLTAGE);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                break;
            case TESTING_PITCH_UP:
                shooterIO.setTurretVoltage(0.0);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MIN_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                break;
            case TESTING_PITCH_DOWN:
                shooterIO.setTurretVoltage(0.0);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                break;
            case HOMING:
                break;
            case OFF:
            default:
                shooterIO.setShooterTargetSpeedRadPerSec(0);
                shooterIO.setPitchTargetElevationAngle(Rotation2d.fromRadians(ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS), RadiansPerSecond.zero());
                shooterIO.setTurretVoltage(0.0);
                // spindexerIO.setSpindexerVoltage(0.0);
                indexerIO.setHorizontalConveyVoltage(0.0);
                indexerIO.setVerticalConveyVoltage(0.0);
                shooterIO.setTriggerVoltage(0.0);
                break;
        }
    }

    public Pose3d getShooterBasePose3d() {
        return ShooterSubsystemConstants.SHOOTER_BASE_HOME_POSE.transformBy(
            new Transform3d(
                    new Transform2d(Translation2d.kZero,
                    new Rotation2d(shooterInputs.turretAngleRad))
                )
            );
    }

    public Pose3d getShooterHoodPose3d() {
        return getShooterBasePose3d().transformBy(
            new Transform3d(
                    ShooterSubsystemConstants.SHOOTER_BASE_TO_HOOD_TRANSFORM.getTranslation(),
                    new Rotation3d(
                        0.0,
                        Math.PI/2 - shooterInputs.pitchElevationAngleRad,
                        0.0
                    )
                )
            );
    }

    public Pose3d getShootFramePose3d() {
        return getShooterBasePose3d().transformBy(
            new Transform3d(
                    ShooterSubsystemConstants.SHOOTER_BASE_TO_HOOD_TRANSFORM
                            .getTranslation()
                            .minus(new Translation3d(ShooterSubsystemConstants.SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS, 0.0, 0.0)),
                    new Rotation3d(
                        0.0,
                        Math.PI/2 - shooterInputs.pitchElevationAngleRad,
                        0.0
                    )
                )
            );
    }

    public Twist3d getShooterBaseTwist3d() {
        // Only considering turret angular velocity for now
        return new Twist3d(
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            shooterInputs.turretAngularSpeedRadPerSec
        );
    }

    public boolean isAimingAlive() {
        return aimingHealthDiagnostics.getStatus() == AimingHealthDiagnostics.AimingHealthStatus.ALIVE;
    }

    public boolean isReadyToShoot() {
        // return isAimingAlive() && spinupDone && turretAimingReady;
        // replace this with isAimingAlive() after logic is complete
        return spinupDone && turretAimingReady;
    }

    public void enableRejectFuelOverride() {
        rejectFuelOverride = true;
    }

    public void disableRejectFuelOverride() {
        rejectFuelOverride = false;
    }

    public void updateJamStatus() {
        if (unjamLoops > 0) {
            isTriggerJammed = true; // Keep forcing the REJECT_FUEL state
            unjamLoops++;
            
            // End the unjam cycle after 20 loops
            if (unjamLoops >= ShooterSubsystemConstants.UNJAM_DURATION_LOOPS) {
                unjamLoops = 0;
                jamDetectionLoops = 0;
                isTriggerJammed = false;
            }
            return; // Exit early so we don't run the detection logic below
        }

        // Check if the trigger is jammed
        boolean currentSpeedIsLow = shooterInputs.triggerAngularSpeedRadPerSec <= 
            Units.rotationsPerMinuteToRadiansPerSecond(ShooterSubsystemConstants.TRIGGER_JAMMED_THRESHOLD_RPM);

        // Only increment the jam counter if we are actively spinning the trigger
        if (spinupDone && currentSpeedIsLow) {
            jamDetectionLoops++;
            if (jamDetectionLoops >= ShooterSubsystemConstants.JAM_DETECTION_THRESHOLD_LOOPS) {
                unjamLoops = 1; // Kick off the unjam sequence
                isTriggerJammed = true;
            }
        } else {
            // Everything is normal, or we aren't shooting. Reset the detector.
            jamDetectionLoops = 0;
            isTriggerJammed = false;
        }
    }

    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }
}
