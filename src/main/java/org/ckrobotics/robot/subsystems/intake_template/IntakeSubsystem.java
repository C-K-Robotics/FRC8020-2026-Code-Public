package org.ckrobotics.robot.subsystems.intake_template;

import org.ckrobotics.robot.subsystems.intake_template.extension.ExtensionIO;
import org.ckrobotics.robot.subsystems.intake_template.extension.ExtensionIOInputsAutoLogged;
import org.ckrobotics.robot.subsystems.intake_template.intake.IntakeIO;
import org.ckrobotics.robot.subsystems.intake_template.intake.IntakeIOInputsAutoLogged;
import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.unicore.lib.util.SubsystemDataProcessor;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
    private final IntakeIO intakeIO;
    private final ExtensionIO extensionIO;

    private final IntakeIOInputsAutoLogged intakeInputs = new IntakeIOInputsAutoLogged();
    private final ExtensionIOInputsAutoLogged extensionInputs = new ExtensionIOInputsAutoLogged();

    // Simulation-related
    private Notifier simNotifier = null;
    private IntakeSimulation intakeSim;

    private double extensionHomeTimeStamp = Double.NaN;
    private boolean isExtensionHomed = false;
    public boolean isIntakeJammed = false;
    // private Timer processFuelTimer = new Timer();
    // private boolean hasTiltedExtension = false;
    private boolean unclogOverride = false;
    private double compensatedKG = 0.0;

    public IntakeSubsystem(IntakeIO intakeIO, ExtensionIO extensionIO) {
        this.intakeIO = intakeIO;
        this.extensionIO = extensionIO;

        extensionIO.resetPosition(Rotation2d.fromRadians(IntakeSubsystemConstants.EXTENSION_HOME_RADIANS));

        SubsystemDataProcessor.createAndStartSubsystemDataProcessor(
                () -> {
                    synchronized (extensionInputs) {
                        synchronized (intakeInputs) {
                            intakeIO.updateInputs(intakeInputs);
                            extensionIO.updateInputs(extensionInputs);
                        }
                    }
                },
                extensionIO, intakeIO);

        if (LoggedRobot.isSimulation() && simNotifier == null) {
            simNotifier = new Notifier(() -> {
                synchronized (extensionInputs) {
                    synchronized (intakeInputs) {
                        intakeIO.updateSimState();
                        extensionIO.updateSimState();
                    }
                }
            });
            simNotifier.startPeriodic(IntakeSubsystemConstants.UPDATE_SIM_INTERVAL_SEC);
        }
    }

    // TODO (Winston): Remove TEMPORARY states once we have the actual wanted states implemented
    public enum WantedState {
        COLLECT_FUEL,
        UNCLOG,
        EXTEND,
        RETRACT,
        HOLD,
        HOME,
        OFF
    }

    private enum SystemState {
        COLLECTING_FUEL,
        UNCLOGGING,
        EXTENDING,
        RETRACTING,
        HOLDING,
        HOMING,
        OFF
    }

    private WantedState wantedState = WantedState.OFF;
    private WantedState previousWantedState = WantedState.OFF;
    private SystemState systemState = SystemState.OFF;

    @Override
    public void periodic() {
        synchronized (extensionInputs) {
            synchronized (intakeInputs) {
                Logger.processInputs("Subsystems/Intake/Extension", extensionInputs);
                Logger.processInputs("Subsystems/Intake/Intake", intakeInputs);

                systemState = handleStateTransition();

                applyState();

                this.previousWantedState = this.wantedState;
                Logger.recordOutput("Subsystems/Intake/SystemState", systemState);
                Logger.recordOutput("Subsystems/Intake/WantedState", wantedState);
            }
        }
    }

    @Override
    public void simulationPeriodic() {
        if (this.intakeSim != null) {
            Logger.recordOutput("Subsystems/Intake/SimulateIntakeFuelCounts", intakeSim.getGamePiecesAmount());
        }
    }

    public void registerSimulation(AbstractDriveTrainSimulation driveTrainSim) {
        this.intakeSim = IntakeSimulation.OverTheBumperIntake(
            "Fuel", driveTrainSim,
            IntakeSubsystemConstants.INTAKE_WIDTH,
            IntakeSubsystemConstants.INTAKE_EXTENSION_LENGTH,
            IntakeSubsystemConstants.INTAKE_SIDE,
            IntakeSubsystemConstants.MAX_NUM_OF_FUELS_IN_INTAKE);
        // TODO (Winston): For now assume intake is always extended in simulation
        this.intakeSim.startIntake();
    }

    public IntakeSimulation getSimulationIntake() {
        return this.intakeSim;
    }

    private SystemState handleStateTransition() {

        return switch (wantedState) {
            case COLLECT_FUEL: {
                yield unclogOverride || isIntakeJammed ? SystemState.UNCLOGGING : SystemState.COLLECTING_FUEL;
            }
            case UNCLOG: {
                yield SystemState.UNCLOGGING;
            }
            case EXTEND: {
                yield SystemState.EXTENDING;
            }
            case RETRACT:{
                yield SystemState.RETRACTING;
            }
            case HOLD: {
                yield SystemState.HOLDING;
            }
            case HOME: {
                if (previousWantedState != WantedState.HOME) {
                    isExtensionHomed = false;
                }

                if (!DriverStation.isDisabled()) {
                    if (Math.abs(extensionInputs.extensionAngularSpeedRadPerSec)
                                    <= IntakeSubsystemConstants.EXTENSION_ZERO_VELOCITY_THRESHOLD_RADIANS_PER_SECOND) {
                        if (Double.isNaN(extensionHomeTimeStamp)) {
                            extensionHomeTimeStamp = Timer.getTimestamp();
                            isExtensionHomed = true;
                            setWantedState(WantedState.OFF);
                            yield SystemState.OFF;
                        }
                    } else {
                        extensionHomeTimeStamp = Double.NaN;
                    }
                }
                yield SystemState.HOMING;
            }
            default: {
                yield SystemState.OFF;
            }
        };
    }

    private void applyState() {
        isIntakeJammed = Math.abs(intakeInputs.intakeAngularSpeedRadPerSec) <= Units.rotationsPerMinuteToRadiansPerSecond(IntakeSubsystemConstants.UNCLOG_OVERRIDE_THRESHOLD_RPM);
        Logger.recordOutput("isIntakeJammed", isIntakeJammed);
        switch (systemState) {
            case COLLECTING_FUEL:
                extensionIO.setVoltage(IntakeSubsystemConstants.getExtendVoltageForAngle(extensionInputs.extensionAngleRad));
                intakeIO.setVoltage(IntakeSubsystemConstants.INTAKE_COLLECT_VOLTAGE);
                break;
            case UNCLOGGING:
                extensionIO.setVoltage(IntakeSubsystemConstants.getExtendVoltageForAngle(extensionInputs.extensionAngleRad));
                intakeIO.setVoltage(IntakeSubsystemConstants.INTAKE_UNCLOG_VOLTAGE);
                break;
            case EXTENDING:
                extensionIO.setVoltage(IntakeSubsystemConstants.getExtendVoltageForAngle(extensionInputs.extensionAngleRad));
                intakeIO.setVoltage(0.0);
                break;
            case RETRACTING:
                // compensatedKG = IntakeSubsystemConstants.EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.get(extensionInputs.extensionAngleRad);
                // extensionIO.setTargetPosition(Rotation2d.fromRotations(Units.radiansToRotations(IntakeSubsystemConstants.FULLY_RETRACTED_EXTENSION_RADIANS)), compensatedKG);    
                extensionIO.setVoltage(IntakeSubsystemConstants.getGravityCompensatedRetractVoltage(extensionInputs.extensionAngleRad));            
                intakeIO.setVoltage(0.0);
                break;
            case HOLDING:
                compensatedKG = IntakeSubsystemConstants.EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.get(extensionInputs.extensionAngleRad);
                extensionIO.setTargetPosition(Rotation2d.fromRotations(Units.radiansToRotations(IntakeSubsystemConstants.HOLD_EXTENSION_RADIANS)), compensatedKG);
                intakeIO.setVoltage(IntakeSubsystemConstants.INTAKE_COLLECT_VOLTAGE);
                break;
            case HOMING:
                extensionIO.setVoltage(IntakeSubsystemConstants.ZEROING_EXTENSION_VOLTAGE);
                break;
            case OFF:
            default:
                extensionIO.setVoltage(0.0);
                intakeIO.setVoltage(0.0);
                break;
        }
    }

    public boolean hasFuel() {
        return getNumOfFuelsInIntake() > 0;
    }

    // TODO (Winston): For now, this method relies on the simulation's fuel count. Once we have actual sensors implemented,
    // we should update this method to use sensor inputs instead of simulation data.
    public int getNumOfFuelsInIntake() {
        return LoggedRobot.isSimulation() && intakeSim != null ? intakeSim.getGamePiecesAmount() : 0;
    }

    public boolean isExtensionHomed() {
        return isExtensionHomed;
    }

    public void enableUnclogOverride() {
        unclogOverride = true;
    }

    public void disableUnclogOverride() {
        unclogOverride = false;
    }

    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }
}
