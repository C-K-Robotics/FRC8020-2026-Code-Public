package org.ckrobotics.robot.subsystems.climb_template;

import org.ckrobotics.robot.subsystems.climb_template.climb.ClimbIO;
import org.ckrobotics.robot.subsystems.climb_template.climb.ClimbIOInputsAutoLogged;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.unicore.lib.util.SubsystemDataProcessor;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ClimbSubsystem extends SubsystemBase {
    private final ClimbIO climbIO;

    private final ClimbIOInputsAutoLogged climbInputs = new ClimbIOInputsAutoLogged();

    // Simulation-related
    private Notifier simNotifier = null;

    private double climberZeroTimestamp = Double.NaN;
    private boolean isClimbHomed = false;

    public enum WantedState {
        CLIMB_EXTEND,
        CLIMB_HOLD,
        CLIMB_RETRACT,
        CLIMB_EXTEND_MANUAL,
        CLIMB_RETRACT_MANUAL,
        HOME,
        OFF
    }

    private enum SystemState {
        CLIMBING_EXTEND,
        CLIMBING_HOLD,
        CLIMBING_RETRACT,
        CLIMBING_EXTEND_MANUAL,
        CLIMBING_RETRACT_MANUAL,
        HOMING,
        OFF
    }

    private WantedState wantedState = WantedState.OFF;
    private SystemState systemState = SystemState.OFF;
    private WantedState previousWantedState = WantedState.OFF;
    
    // private boolean hasCageEntered = false;
    // private boolean isAllowedToCheckIfCageHasEntered = false;

    // private double carriageSetpointInMeters = 0.0;
    // private double climberRollerVoltageSetpoint = 0.0;

    public ClimbSubsystem(ClimbIO climbIO) {
        this.climbIO = climbIO;
        climbIO.resetClimbPositionInMeters(ClimbSubsystemConstants.MIN_CLIMB_HEIGHT_METERS);
        SubsystemDataProcessor.createAndStartSubsystemDataProcessor(
                () -> {
                    synchronized (climbInputs) {
                        climbIO.updateInputs(climbInputs);
                    }
                },
                climbIO);

        if (LoggedRobot.isSimulation() && simNotifier == null) {
            simNotifier = new Notifier(() -> {
                synchronized (climbInputs) {
                    climbIO.updateSimState();
                }
            });
            simNotifier.startPeriodic(ClimbSubsystemConstants.UPDATE_SIM_INTERVAL_SEC);
        }
    }

    @Override
    public void periodic() {
        synchronized (climbInputs) {
            Logger.processInputs("Subsystems/Climb", climbInputs);

            systemState = handleStateTransition();

            // Logger.recordOutput("Subsystems/Climber/hasCage", getHasCage());
            // Logger.recordOutput("Subsystems/Climber/isCarriageAtPosition", isCarriageAtPosition(0.0));

            if (DriverStation.isDisabled()) {
                systemState = SystemState.OFF;
            }

            switch (systemState) {
                case CLIMBING_EXTEND:
                    climbIO.setClimbTargetPositionInMeters(ClimbSubsystemConstants.MAX_CLIMB_HEIGHT_METERS);
                    break;
                case CLIMBING_RETRACT:
                    climbIO.setClimbTargetPositionInMeters(ClimbSubsystemConstants.MIN_CLIMB_HEIGHT_METERS);
                    break;
                case CLIMBING_HOLD:
                    climbIO.setClimbTargetPositionInMeters(ClimbSubsystemConstants.HOLD_CLIMB_HEIGHT_METERS);
                    break;
                case CLIMBING_EXTEND_MANUAL:
                    climbIO.setClimbVoltage(ClimbSubsystemConstants.CLIMB_EXTEND_VOLTAGE);
                    break;
                case CLIMBING_RETRACT_MANUAL:
                    climbIO.setClimbVoltage(ClimbSubsystemConstants.CLIMB_RETRACT_VOLTAGE);
                    break;
                case HOMING:
                    climbIO.resetClimbPositionInMeters(ClimbSubsystemConstants.MIN_CLIMB_HEIGHT_METERS);
                    climbIO.setClimbTargetPositionInMeters(ClimbSubsystemConstants.MIN_CLIMB_HEIGHT_METERS);
                    break;
                case OFF:
                default:
                    climbIO.setClimbVoltage(0.0);
                    break;
            }

            previousWantedState = wantedState;

            Logger.recordOutput("Subsystems/Climb/WantedState", wantedState);
            Logger.recordOutput("Subsystems/Climb/SystemState", systemState);
        }
    }

    @Override
    public void simulationPeriodic() {
    }

    private SystemState handleStateTransition() {
        switch (wantedState) {
            case CLIMB_EXTEND -> {
                return SystemState.CLIMBING_EXTEND;
            }
            case CLIMB_RETRACT -> {
                return SystemState.CLIMBING_RETRACT;
            }
            case CLIMB_HOLD -> {
                return SystemState.CLIMBING_HOLD;
            }
            case CLIMB_EXTEND_MANUAL -> {
                return SystemState.CLIMBING_EXTEND_MANUAL;
            }
            case CLIMB_RETRACT_MANUAL -> {
                return SystemState.CLIMBING_RETRACT_MANUAL;
            }
            case HOME -> {
                return SystemState.HOMING;
            }
            default -> {
                return SystemState.OFF;
            }
        }
    }

    public void setNeutralMode(NeutralModeValue neutralMode) {
        synchronized (climbInputs) {
            climbIO.setNeutralMode(neutralMode);
        }
    }

    // public boolean hasHomeCompleted() {
    //     return isClimbHomed;
    // }

    // public boolean getHasCage() {
    //     return hasCageEntered;
    // }

    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }
}
