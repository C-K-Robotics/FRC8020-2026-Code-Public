package org.ckrobotics.robot.subsystems.intake_template.intake;

import com.ctre.phoenix6.signals.NeutralModeValue;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.SubsystemDataProcessor;

public interface IntakeIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    public class IntakeIOInputs {
        // Intake States
        public double intakeAngularSpeedRadPerSec = 0.0;

        // Telemetry
        public double intakeAppliedVolts = 0.0;
        public double intakeSupplyCurrentAmps = 0.0;
        public double intakeStatorCurrentAmps = 0.0;
        public double intakeTemperatureC = 0.0;
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void updateSimState() {}

    default void setVoltage(double voltage) {}

    // TODO (Winston): Reconsider if we need this for the intake, switching between brake and coast mode is not as critical
    default void setNeutralMode(NeutralModeValue neutralMode) {}

    @Override
    default void refreshData() {}
}
