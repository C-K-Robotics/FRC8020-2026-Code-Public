package org.ckrobotics.robot.subsystems.shooter_template.spindexer;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.SubsystemDataProcessor;


public interface SpindexerIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    class SpindexerIOInputs {
        // Spindexer States
        public double spindexerAngularSpeedRadPerSec = 0.0;

        // Telemetry
        public double spindexerAppliedVolts = 0.0;
        public double spindexerSupplyCurrentAmps = 0.0;
        public double spindexerStatorCurrentAmps = 0.0;
        public double spindexerTemperatureC = 0.0;
    }

    default void updateInputs(SpindexerIOInputs inputs) {}

    default void updateSimState() {}

    default void setSpindexerTargetSpeedRadPerSec(double speed) {}

    default void setSpindexerVoltage(double voltage) {}

    @Override
    default void refreshData() {}
}
