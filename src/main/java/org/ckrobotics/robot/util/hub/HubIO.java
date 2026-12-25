package org.ckrobotics.robot.util.hub;

import static edu.wpi.first.units.Units.Seconds;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;

public interface HubIO {
    default void updateInputs(HubIOInputsAutoLogged inputs) {}

    default boolean isHubActive() {
        return false;
    }

    default double getShiftTimerCountDown() {
        return 0.0;
    }

    default boolean hasShiftTimerElapsed(double periodSeconds) {
        return false;
    }

    default boolean hasShiftTimerElapsed(Time period) {
        return hasShiftTimerElapsed(period.in(Seconds));
    }

    default boolean isShiftTimerRunning() {
        return false;
    }

    @AutoLog
    class HubIOInputs {
        public double matchTime = -1.0;
        public HubState hubState = HubState.IDLE;
        public String gameData = "";
    }

    public enum HubState {
        AUTO,
        TRANSITION_SHIFT,
        SHIFT1,
        SHIFT2,
        SHIFT3,
        SHIFT4,
        ENDGAME,
        IDLE
    }
}
