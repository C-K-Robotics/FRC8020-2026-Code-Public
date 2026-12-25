package org.ckrobotics.robot.subsystems.shooter_template.indexer;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.SubsystemDataProcessor;


public interface IndexerIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    class IndexerIOInputs {
        // Indexer States
        public double horizontalConveyAngularSpeedRadPerSec = 0.0;
        public double verticalConveyAngularSpeedRadPerSec = 0.0;

        // Telemetry
        public double horizontalConveyAppliedVolts = 0.0;
        public double horizontalConveySupplyCurrentAmps = 0.0;
        public double horizontalConveyStatorCurrentAmps = 0.0;
        public double horizontalConveyTemperatureC = 0.0;
        public double verticalConveyAppliedVolts = 0.0;
        public double verticalConveySupplyCurrentAmps = 0.0;
        public double verticalConveyStatorCurrentAmps = 0.0;
        public double verticalConveyTemperatureC = 0.0;
    }

    default void updateInputs(IndexerIOInputs inputs) {}
    
    default void updateSimState() {}

    default void setHorizontalConveyTargetSpeedRadPerSec(double speed) {}
    default void setVerticalConveyTargetSpeedRadPerSec(double speed) {}

    default void setHorizontalConveyVoltage(double voltage) {}
    default void setVerticalConveyVoltage(double voltage) {}
    @Override
    default void refreshData() {}
}
