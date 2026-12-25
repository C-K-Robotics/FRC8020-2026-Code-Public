package org.ckrobotics.robot.subsystems.intake_template.extension;

import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystemConfig;
import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystemConstants;
import org.unicore.lib.util.ConfigureSlot0Gains;
import org.unicore.lib.util.CanDeviceId;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.phoenix6.Phoenix6Util;
import org.unicore.lib.util.phoenix6.TalonFXFactory;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import static edu.wpi.first.units.Units.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ExtensionIOTalonFX implements ExtensionIO {
    private final TalonFX extension;
    private DCMotorSim extensionSim;    // TODO (Winston): Intake Extension should be an arm-like mechanism, so we should use single-jointed arm sim

    private final StatusSignal<Angle> extensionAngleRot;
    private final StatusSignal<AngularVelocity> extensionAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> extensionAppliedVolts;
    private final StatusSignal<Current> extensionSupplyCurrentAmps;
    private final StatusSignal<Current> extensionStatorCurrentAmps;
    private final StatusSignal<Temperature> extensionTemperatureC;

    private final VoltageOut extensionVoltageRequest = new VoltageOut(0.0);
    private final PositionVoltage extensionPositonRequest = new PositionVoltage(0.0).withSlot(0);

    public ExtensionIOTalonFX(String paramFileName) {
        var intakeConfig = new ParamsLoader<>(paramFileName, IntakeSubsystemConfig.class)
                            .getConfig().getIntakeConfig();
        var config = intakeConfig.getExtensionIOConfig();
        extension = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getMotorID(), intakeConfig.getCanBus()));

        TalonFXConfiguration configuration = new TalonFXConfiguration();
        configuration.MotorOutput.NeutralMode = config.getNeutralMode();
        configuration.MotorOutput.Inverted = config.getMotorInverted();
        configuration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.isSupplyCurrentLimitEnable();
        configuration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.isStatorCurrentLimitEnable();
        configuration.CurrentLimits.SupplyCurrentLimit = config.getSupplyCurrentLimit();
        configuration.CurrentLimits.StatorCurrentLimit = config.getStatorCurrentLimit();

        configuration.Slot0 = new ConfigureSlot0Gains(
            config.getMotorGains().getKP(),
            config.getMotorGains().getKI(),
            config.getMotorGains().getKD(),
            config.getMotorGains().getKV(),
            config.getMotorGains().getKS(),
            config.getMotorGains().getKG()
        );

        configuration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        configuration.Feedback.RotorToSensorRatio = 1.0;
        configuration.Feedback.SensorToMechanismRatio = IntakeSubsystemConstants.EXTENSION_GEAR_RATIO;

        extension.getConfigurator().apply(configuration);

        // Simulation Logic
        if (Utils.isSimulation()) {
            extensionSim = new DCMotorSim(
                IntakeSubsystemConstants.EXTENSION_MODEL,
                IntakeSubsystemConstants.EXTENSION_MOTOR.getMotor()
            );

            var simState = extension.getSimState();
            simState.Orientation = ChassisReference.CounterClockwise_Positive;
            simState.setMotorType(IntakeSubsystemConstants.EXTENSION_MOTOR.getSimType());
        }

        extensionAngleRot = extension.getPosition();
        extensionAngularSpeedRPS = extension.getVelocity();
        extensionAppliedVolts = extension.getMotorVoltage();
        extensionSupplyCurrentAmps = extension.getSupplyCurrent();
        extensionStatorCurrentAmps = extension.getStatorCurrent();
        extensionTemperatureC = extension.getDeviceTemp();
    }

    @Override
    public void updateInputs(ExtensionIOInputs inputs) {
        inputs.extensionAngleRad = Units.rotationsToRadians(extensionAngleRot.getValueAsDouble());
        inputs.extensionAngularSpeedRadPerSec = Units.rotationsToRadians(extensionAngularSpeedRPS.getValueAsDouble());
        inputs.extensionAppliedVolts = extensionAppliedVolts.getValueAsDouble();
        inputs.extensionSupplyCurrentAmps = extensionSupplyCurrentAmps.getValueAsDouble();
        inputs.extensionStatorCurrentAmps = extensionStatorCurrentAmps.getValueAsDouble();
        inputs.extensionTemperatureC = extensionTemperatureC.getValueAsDouble();
    }

    @Override
    public void updateSimState() {
        this.updateSim(IntakeSubsystemConstants.UPDATE_SIM_INTERVAL_SEC, RobotController.getBatteryVoltage());
    }

    public void updateSim(double dtSeconds, double supplyVoltage) {
        var simState = extension.getSimState();
        simState.setSupplyVoltage(supplyVoltage);

        // Set the inputs to the motor simulation, and update the motor simulation
        var motorVoltage = simState.getMotorVoltageMeasure();
        extensionSim.setInputVoltage(motorVoltage.in(Volts));
        extensionSim.update(dtSeconds);

        // Apply the simulated outputs to the TalonFX sim state
        simState.setRotorVelocity(
            Units.radiansToRotations(extensionSim.getAngularVelocityRadPerSec()) * IntakeSubsystemConstants.EXTENSION_GEAR_RATIO);
        simState.setRawRotorPosition(
            Units.radiansToRotations(extensionSim.getAngularPositionRad()) * IntakeSubsystemConstants.EXTENSION_GEAR_RATIO);
    }

    @Override
    public void resetPosition(Rotation2d position) {
        extension.setPosition(position.getRotations());
    }

    @Override
    public void setTargetPosition(Rotation2d position, double compensatedKG) {
        extension.setControl(extensionPositonRequest.withPosition(position.getRotations()).withFeedForward(compensatedKG));
    }

    @Override
    public void setVoltage(double voltage) {
        extension.setControl(Phoenix6Util.voltageControlLimit(extensionVoltageRequest, voltage));
    }

    @Override
    public void setNeutralMode(NeutralModeValue neutralMode) {
        extension.setNeutralMode(neutralMode);
    }

    @Override
    public void refreshData() {
        BaseStatusSignal.refreshAll(
            extensionAngleRot,
            extensionAngularSpeedRPS,
            extensionAppliedVolts,
            extensionSupplyCurrentAmps,
            extensionStatorCurrentAmps,
            extensionTemperatureC
        );
    }
}
