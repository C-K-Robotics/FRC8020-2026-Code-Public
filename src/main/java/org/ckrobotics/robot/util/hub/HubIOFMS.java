package org.ckrobotics.robot.util.hub;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class HubIOFMS implements HubIO {
    private static final String BLUE_ALLIANCE_COLOR = "#1d1ca0";
    private static final String RED_ALLIANCE_COLOR = "#b30000";

    private enum TimerStatusColor {
        GREEN("#00ff00"),
        YELLOW("#ffff00"),
        RED("#ff0000");

        private final String color;

        TimerStatusColor(String color) {
            this.color = color;
        }

        public String getColor() {
            return color;
        }
    }

    private static final double SHIFT1_START_TIME_SECONDS = 130.0;
    private static final double SHIFT2_START_TIME_SECONDS = 105.0;
    private static final double SHIFT3_START_TIME_SECONDS = 80.0;
    private static final double SHIFT4_START_TIME_SECONDS = 55.0;
    private static final double ENDGAME_START_TIME_SECONDS = 30.0;

    private static final double TRANSITION_INTO_ALLIANCE_SHIFT_TIME_SECONDS_LEVEL1 = 10.0;
    private static final double TRANSITION_INTO_ALLIANCE_SHIFT_TIME_SECONDS_LEVEL2 = 5.0;
    private static final double TRANSITION_INTO_OPPONENT_SHIFT_TIME_SECONDS = 5.0;


    private boolean isHubActive = false;
    private double totalTimeOfShiftActive = 0.0;
    private double totalTimeOfShiftInactive = 0.0;
    private String autoWinColor = "#ffffff";
    private TimerStatusColor shiftTimerStatus = TimerStatusColor.RED;
    private double timeLeftInShift = 130.0;
    private double shiftEndTime = 0.0;

    public HubIOFMS() {}

    @Override
    public void updateInputs(HubIOInputsAutoLogged inputs) {
        inputs.matchTime = DriverStation.getMatchTime();
        inputs.gameData = DriverStation.getGameSpecificMessage();
        updateHubStatus(inputs);

        Logger.recordOutput("Hub/ShiftTimerCountDown", inputs.hubState == HubState.IDLE ? 0.0 : timeLeftInShift);
        Logger.recordOutput("Hub/IsHubActive", isHubActive);
        Logger.recordOutput("Hub/AutoWinColor", autoWinColor);
        Logger.recordOutput("Hub/ShiftTimerStatus", shiftTimerStatus.getColor());
    }

    @Override
    public boolean isHubActive() {
        return isHubActive;
    }

    @Override
    public double getShiftTimerCountDown() {
        return timeLeftInShift;
    }

    @Override
    public boolean hasShiftTimerElapsed(double periodSeconds) {
        return timeLeftInShift <= 0;
    }

    @Override
    public boolean isShiftTimerRunning() {
        return DriverStation.isEnabled() && !DriverStation.isAutonomous();
    }

    private void updateHubStatus(HubIOInputsAutoLogged inputs) {
        // if (shiftTimerActive.hasElapsed(totalTimeOfShiftActive)) {
        //     totalTimeOfShiftActive = 0.0;
        //     shiftTimerStatus = TimerStatusColor.RED;
        // }

        // if (shiftTimerInactive.hasElapsed(totalTimeOfShiftInactive)) {
        //     totalTimeOfShiftInactive = 0.0;
        // }

        Optional<Alliance> alliance = DriverStation.getAlliance();

        // If we have no alliance, we cannot be enabled, therefore no hub.
        if (alliance.isEmpty() || DriverStation.isDisabled()) {
            inputs.hubState = HubState.IDLE;
            isHubActive = false;
            shiftTimerStatus = TimerStatusColor.RED;
            totalTimeOfShiftActive = 0.0;
            totalTimeOfShiftInactive = 0.0;
            return;
        }

        if (DriverStation.isAutonomousEnabled()) {
            // AUTO Period
            inputs.hubState = HubState.AUTO;
            isHubActive = true;
            shiftTimerStatus = TimerStatusColor.GREEN;
            return;
        }

        // If we have no game data, we cannot determine the hub status, so we default to active.
        if (inputs.gameData.isEmpty()) {
            inputs.hubState = HubState.IDLE;
            isHubActive = true;
            shiftTimerStatus = TimerStatusColor.GREEN;
            return;
        }
        boolean isBlueInactiveFirst = false;
        switch (inputs.gameData.charAt(0)) {
            case 'B' -> isBlueInactiveFirst = true;
            case 'R' -> isBlueInactiveFirst = false;
            default -> {
                // If the first character of the game data is not 'B' or 'R', we cannot determine the hub status, so we default to active.
                inputs.hubState = HubState.IDLE;
                isHubActive = true;
                shiftTimerStatus = TimerStatusColor.GREEN;
                return;
            }
        }

        // Determine if shift 1 is active based on alliance and game data
        boolean isShift1Active = switch (alliance.get()) {
            case Blue -> !isBlueInactiveFirst;
            case Red -> isBlueInactiveFirst;
        };
        boolean isOpponentShiftEnding = false;
        double timeLeftInOpponentShift = 0.0;

        if (inputs.matchTime > SHIFT1_START_TIME_SECONDS) {
            // Transition Shift
            inputs.hubState = HubState.TRANSITION_SHIFT;
            isHubActive = true;
            totalTimeOfShiftActive = isShift1Active ? 35.0 : 10.0;
            shiftEndTime = isShift1Active ? SHIFT2_START_TIME_SECONDS : SHIFT1_START_TIME_SECONDS;

        } else if (inputs.matchTime > SHIFT2_START_TIME_SECONDS) {
            // Shift 1
            inputs.hubState = HubState.SHIFT1;
            isHubActive = isShift1Active;
            if(!isShift1Active){
                totalTimeOfShiftInactive = 25.0;
                shiftEndTime = SHIFT2_START_TIME_SECONDS;
            }
        } else if (inputs.matchTime > SHIFT3_START_TIME_SECONDS) {
            // Shift 2
            inputs.hubState = HubState.SHIFT2;
            isHubActive = !isShift1Active;
            if (!isShift1Active) {
                totalTimeOfShiftActive = 25.0;
            } else {
                totalTimeOfShiftInactive = 25.0;
                if (inputs.matchTime - SHIFT3_START_TIME_SECONDS < TRANSITION_INTO_OPPONENT_SHIFT_TIME_SECONDS) {
                    isOpponentShiftEnding = true;
                    timeLeftInOpponentShift = inputs.matchTime - SHIFT3_START_TIME_SECONDS;
                }
            }
            shiftEndTime = SHIFT3_START_TIME_SECONDS;
        } else if (inputs.matchTime > SHIFT4_START_TIME_SECONDS) {
            // Shift 3
            inputs.hubState = HubState.SHIFT3;
            isHubActive = isShift1Active;
            if (isShift1Active) {
                totalTimeOfShiftActive = 25.0;
            } else {
                totalTimeOfShiftInactive = 25.0;
                if (inputs.matchTime - SHIFT4_START_TIME_SECONDS < TRANSITION_INTO_OPPONENT_SHIFT_TIME_SECONDS) {
                    isOpponentShiftEnding = true;
                    timeLeftInOpponentShift = inputs.matchTime - SHIFT4_START_TIME_SECONDS;
                }
            }
            shiftEndTime = SHIFT4_START_TIME_SECONDS;
        } else if (inputs.matchTime > ENDGAME_START_TIME_SECONDS) {
            // Shift 4
            inputs.hubState = HubState.SHIFT4;
            isHubActive = !isShift1Active;
            if (!isShift1Active) {
                totalTimeOfShiftActive = 55.0;
            } else {
                totalTimeOfShiftInactive = 25.0;
                if (inputs.matchTime - ENDGAME_START_TIME_SECONDS < TRANSITION_INTO_OPPONENT_SHIFT_TIME_SECONDS) {
                    isOpponentShiftEnding = true;
                    timeLeftInOpponentShift = inputs.matchTime - ENDGAME_START_TIME_SECONDS;
                }
            }
            shiftEndTime = isShift1Active ? ENDGAME_START_TIME_SECONDS : 0.0;
        } else {
            // Endgame
            inputs.hubState = HubState.ENDGAME;
            isHubActive = true;
            if (isShift1Active) {
                totalTimeOfShiftActive = 30.0;
                shiftEndTime = 0.0;
            }
        }

        timeLeftInShift = inputs.matchTime - shiftEndTime;

        // Update shift timer status color based on remaining time and hub activity
        if (isShiftTimerRunning()) {
            shiftTimerStatus = isHubActive ? TimerStatusColor.GREEN : TimerStatusColor.RED;
        } else if (isOpponentShiftEnding) {
            shiftTimerStatus = timeLeftInOpponentShift % 0.25 <= 0.125 ? TimerStatusColor.YELLOW : TimerStatusColor.RED;
        }

        if (isHubActive == true && getShiftTimerCountDown() < TRANSITION_INTO_ALLIANCE_SHIFT_TIME_SECONDS_LEVEL2){
            shiftTimerStatus = timeLeftInShift % 0.25 <= 0.125 ? TimerStatusColor.RED : shiftTimerStatus;
        }
        else if (isHubActive == true && getShiftTimerCountDown() < TRANSITION_INTO_ALLIANCE_SHIFT_TIME_SECONDS_LEVEL1){
            shiftTimerStatus = timeLeftInShift % 1 <= 0.5 ? TimerStatusColor.YELLOW : shiftTimerStatus;
        }

        if (isBlueInactiveFirst) autoWinColor = BLUE_ALLIANCE_COLOR;
        else autoWinColor = RED_ALLIANCE_COLOR;
    }
}
