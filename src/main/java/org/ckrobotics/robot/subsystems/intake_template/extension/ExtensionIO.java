package org.ckrobotics.robot.subsystems.intake_template.extension;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.SubsystemDataProcessor;

public interface ExtensionIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    public class ExtensionIOInputs {
        // Extension States
        public double extensionAngleRad = 0.0;
        public double extensionAngularSpeedRadPerSec = 0.0;

        // Telemetry
        public double extensionAppliedVolts = 0.0;
        public double extensionSupplyCurrentAmps = 0.0;
        public double extensionStatorCurrentAmps = 0.0;
        public double extensionTemperatureC = 0.0;
    }

    default void updateInputs(ExtensionIOInputs inputs) {}

    default void updateSimState() {}

    default void resetPosition(Rotation2d position) {}

    default void setTargetPosition(Rotation2d position, double compensatedKG) {}

    default void setVoltage(double voltage) {}

    default void setNeutralMode(NeutralModeValue neutralMode) {}

    @Override
    default void refreshData() {}
}
