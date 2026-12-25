package org.ckrobotics.robot.subsystems.climb_template.climb;

import com.ctre.phoenix6.signals.NeutralModeValue;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.SubsystemDataProcessor;

public interface ClimbIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    class ClimbIOInputs {
        // Climb States
        public double climbPositionInMeters = 0.0;
        public double climbSupplyCurrentAmps = 0.0;
        public double climbStatorCurrentAmps = 0.0;
        public double climbTemperatureC = 0.0;
    }

    default void updateInputs(ClimbIOInputs inputs) {}

    default void updateSimState() {}

    default void resetClimbPositionInMeters(double positionInMeters) {}
    
    default void setClimbVoltage(double voltage) {}

    default void setClimbTargetPositionInMeters(double positionInMeters) {}

    default void setNeutralMode(NeutralModeValue neutralMode) {}

    @Override
    default void refreshData() {}
}
