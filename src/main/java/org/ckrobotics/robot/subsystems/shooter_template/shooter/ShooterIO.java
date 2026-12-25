package org.ckrobotics.robot.subsystems.shooter_template.shooter;

import org.littletonrobotics.junction.AutoLog;
import org.unicore.lib.util.ConfigureSlot0Gains;
import org.unicore.lib.util.SubsystemDataProcessor;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;


public interface ShooterIO extends SubsystemDataProcessor.IODataRefresher {

    @AutoLog
    class ShooterIOInputs {
        // Shooter States, including calculated shoot velocity
        // TODO: need some kind of velocity mapping based on shooterAngularSpeedRadPerSec
        public double triggerAngularSpeedRadPerSec = 0.0;
        public double turretAngleRad = 0.0;
        public double turretAngularSpeedRadPerSec = 0.0;
        public double pitchElevationAngleRad = 0.0;
        public double pitchElevationAngularSpeedRadPerSec = 0.0;
        public double shooterUpAngularSpeedRadPerSec = 0.0;
        public double shooterDownAngularSpeedRadPerSec = 0.0;

        // Telemetry
        public double triggerSupplyCurrentAmps = 0.0;
        public double triggerStatorCurrentAmps = 0.0;
        public double triggerTemperatureC = 0.0;
        public double triggerAppliedVolts = 0.0;
        public double turretAppliedVolts = 0.0;
        public double turretSupplyCurrentAmps = 0.0;
        public double turretStatorCurrentAmps = 0.0;
        public double turretTemperatureC = 0.0;
        public double pitchAppliedVolts = 0.0;
        public double pitchSupplyCurrentAmps = 0.0;
        public double pitchStatorCurrentAmps = 0.0;
        public double pitchTemperatureC = 0.0;
        public double shooterUpAppliedVolts = 0.0;
        public double shooterUpSupplyCurrentAmps = 0.0;
        public double shooterUpStatorCurrentAmps = 0.0;
        public double shooterUpTemperatureC = 0.0;
        public double shooterDownAppliedVolts = 0.0;
        public double shooterDownSupplyCurrentAmps = 0.0;
        public double shooterDownStatorCurrentAmps = 0.0;
        public double shooterDownTemperatureC = 0.0;
    }

    default void updateInputs(ShooterIOInputs inputs) {}

    default void updateSimState() {}

    default void setTriggerTargetSpeedRadPerSec(double speed) {}
    default void setShooterTargetSpeedRadPerSec(double speed) {}
    default void setTurretTargetAngle(Rotation2d angle, AngularVelocity angularVelocity, Rotation2d currentAngle) {}
    default void setPitchTargetElevationAngle(Rotation2d angle, AngularVelocity angularVelocity) {}

    default void setTriggerVoltage(double voltage) {}
    default void setShooterVoltage(double voltage) {}
    default void setTurretVoltage(double voltage) {}
    default void setPitchElevationVoltage(double voltage) {}

    default void resetTurretAngle(Rotation2d angle) {}
    default void resetPitchElevationAngle(Rotation2d angle) {}

    default ConfigureSlot0Gains getTurretGains() { return null; }
    default ConfigureSlot0Gains getPitchGains() { return null; }

    default void setShooterNeutralMode(NeutralModeValue neutralMode) {}

    @Override
    default void refreshData() {}
}
