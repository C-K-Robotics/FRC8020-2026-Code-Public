package org.ckrobotics.robot.subsystems.intake_template.intake;

import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystemConfig;
import org.ckrobotics.robot.subsystems.intake_template.IntakeSubsystemConstants;
import org.unicore.lib.util.CanDeviceId;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.phoenix6.Phoenix6Util;
import org.unicore.lib.util.phoenix6.TalonFXFactory;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import static edu.wpi.first.units.Units.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class IntakeIOTalonFX implements IntakeIO {
    private final TalonFX intake;
    private DCMotorSim intakeSim;

    private final StatusSignal<AngularVelocity> intakeAngularSpeedRPS;
    private final StatusSignal<Voltage> intakeAppliedVolts;
    private final StatusSignal<Current> intakeSupplyCurrentAmps;
    private final StatusSignal<Current> intakeStatorCurrentAmps;
    private final StatusSignal<Temperature> intakeTemperatureC;

    private final VoltageOut intakeVoltageRequest = new VoltageOut(0.0);

    public IntakeIOTalonFX(String paramFileName) {
        var intakeConfig = new ParamsLoader<>(paramFileName, IntakeSubsystemConfig.class)
                            .getConfig().getIntakeConfig();
        var config = intakeConfig.getIntakeIOConfig();

        intake = TalonFXFactory.createDefaultTalon(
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

        configuration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        configuration.Feedback.RotorToSensorRatio = 1.0;
        configuration.Feedback.SensorToMechanismRatio = IntakeSubsystemConstants.INTAKE_GEAR_RATIO;

        intake.getConfigurator().apply(configuration);

        // Simulation Logic
        if (Utils.isSimulation()) {
            intakeSim = new DCMotorSim(
                IntakeSubsystemConstants.INTAKE_MODEL,
                IntakeSubsystemConstants.INTAKE_MOTOR.getMotor()
            );

            var simState = intake.getSimState();
            simState.Orientation = ChassisReference.CounterClockwise_Positive;
            simState.setMotorType(IntakeSubsystemConstants.INTAKE_MOTOR.getSimType());
        }

        intakeAngularSpeedRPS = intake.getVelocity();
        intakeAppliedVolts = intake.getMotorVoltage();
        intakeSupplyCurrentAmps = intake.getSupplyCurrent();
        intakeStatorCurrentAmps = intake.getStatorCurrent();
        intakeTemperatureC = intake.getDeviceTemp();
    }

    @Override
    public void updateSimState() {
        this.updateSim(IntakeSubsystemConstants.UPDATE_SIM_INTERVAL_SEC, RobotController.getBatteryVoltage());
    }

    public void updateSim(double dtSeconds, double supplyVoltage) {
        var simState = intake.getSimState();
        simState.setSupplyVoltage(supplyVoltage);

        // Set the inputs to the motor simulation, and update the motor simulation
        var motorVoltage = simState.getMotorVoltageMeasure();
        intakeSim.setInputVoltage(motorVoltage.in(Volts));
        intakeSim.update(dtSeconds);

        // Apply the simulated outputs to the TalonFX sim state
        simState.setRotorVelocity(
            Units.radiansToRotations(intakeSim.getAngularVelocityRadPerSec()) * IntakeSubsystemConstants.INTAKE_GEAR_RATIO);
        simState.setRawRotorPosition(
            Units.radiansToRotations(intakeSim.getAngularPositionRad()) * IntakeSubsystemConstants.INTAKE_GEAR_RATIO);
    }


    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.intakeAngularSpeedRadPerSec = Units.rotationsToRadians(intakeAngularSpeedRPS.getValueAsDouble());
        inputs.intakeAppliedVolts = intakeAppliedVolts.getValueAsDouble();
        inputs.intakeSupplyCurrentAmps = intakeSupplyCurrentAmps.getValueAsDouble();
        inputs.intakeStatorCurrentAmps = intakeStatorCurrentAmps.getValueAsDouble();
        inputs.intakeTemperatureC = intakeTemperatureC.getValueAsDouble();
    }

    @Override
    public void setVoltage(double voltage) {
        intake.setControl(Phoenix6Util.voltageControlLimit(intakeVoltageRequest, voltage));
    }

    @Override
    public void setNeutralMode(NeutralModeValue neutralMode) {
        intake.setNeutralMode(neutralMode);
    }

    @Override
    public void refreshData() {
        BaseStatusSignal.refreshAll(
            intakeAngularSpeedRPS,
            intakeAppliedVolts,
            intakeSupplyCurrentAmps,
            intakeStatorCurrentAmps,
            intakeTemperatureC
        );
    }
}
