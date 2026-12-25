package org.ckrobotics.robot.subsystems.shooter_template.indexer;

import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConfig;
import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConstants;
import org.unicore.lib.util.CanDeviceId;
import org.unicore.lib.util.ConfigureSlot0Gains;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.phoenix6.Phoenix6Util;
import org.unicore.lib.util.phoenix6.TalonFXFactory;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.sim.ChassisReference;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class IndexerIOTalonFX implements IndexerIO {
    private final TalonFX horizontalConvey;
    private final TalonFX verticalConvey;
    private DCMotorSim horizontalConveySim;
    private DCMotorSim verticalConveySim;

    // Horizontal Convey signals
    private final StatusSignal<AngularVelocity> horizontalConveyAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> horizontalConveyAppliedVolts;
    private final StatusSignal<Current> horizontalConveySupplyCurrentAmps;
    private final StatusSignal<Current> horizontalConveyStatorCurrentAmps;
    private final StatusSignal<Temperature> horizontalConveyTemperatureC;

    // Vertical Convey signals
    private final StatusSignal<AngularVelocity> verticalConveyAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> verticalConveyAppliedVolts;
    private final StatusSignal<Current> verticalConveySupplyCurrentAmps;
    private final StatusSignal<Current> verticalConveyStatorCurrentAmps;
    private final StatusSignal<Temperature> verticalConveyTemperatureC;

    private final VoltageOut horizontalConveyVoltageRequest = new VoltageOut(0.0);
    private final VoltageOut verticalConveyVoltageRequest = new VoltageOut(0.0);

    private final VelocityVoltage horizontalConveyVelocityRequest = new VelocityVoltage(0.0);
    private final VelocityVoltage verticalConveyVelocityRequest = new VelocityVoltage(0.0);

    private TalonFXConfiguration horizontalConveyConfiguration = new TalonFXConfiguration();
    private TalonFXConfiguration verticalConveyConfiguration = new TalonFXConfiguration();

    public IndexerIOTalonFX(String paramFileName) {
        var shooterConfig = new ParamsLoader<>(paramFileName, ShooterSubsystemConfig.class)
                            .getConfig().getShooterConfig();
        var config = shooterConfig.getIndexerIOConfig();

        horizontalConvey = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getHorizontalConvey().getMotorID(), shooterConfig.getCanBus()));
        verticalConvey = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getVerticalConvey().getMotorID(), shooterConfig.getCanBus()));

        // Horizontal Convey Configuration
        horizontalConveyConfiguration.MotorOutput.NeutralMode = config.getHorizontalConvey().getNeutralMode();
        horizontalConveyConfiguration.MotorOutput.Inverted = config.getHorizontalConvey().getMotorInverted();
        horizontalConveyConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getHorizontalConvey().isSupplyCurrentLimitEnable();
        horizontalConveyConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getHorizontalConvey().isStatorCurrentLimitEnable();
        horizontalConveyConfiguration.CurrentLimits.SupplyCurrentLimit = config.getHorizontalConvey().getSupplyCurrentLimit();
        horizontalConveyConfiguration.CurrentLimits.StatorCurrentLimit = config.getHorizontalConvey().getStatorCurrentLimit();

        horizontalConveyConfiguration.Slot0 = new ConfigureSlot0Gains(
            config.getHorizontalConvey().getMotorGains().getKP(),
            config.getHorizontalConvey().getMotorGains().getKI(),
            config.getHorizontalConvey().getMotorGains().getKD(),
            config.getHorizontalConvey().getMotorGains().getKV(),
            config.getHorizontalConvey().getMotorGains().getKS()
        );

        horizontalConveyConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        horizontalConveyConfiguration.Feedback.RotorToSensorRatio = 1.0;
        horizontalConveyConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.HORIZONTAL_CONVEY_GEAR_RATIO;

        horizontalConvey.getConfigurator().apply(horizontalConveyConfiguration);

        // Vertical Convey Configuration
        verticalConveyConfiguration.MotorOutput.NeutralMode = config.getVerticalConvey().getNeutralMode();
        verticalConveyConfiguration.MotorOutput.Inverted = config.getVerticalConvey().getMotorInverted();
        verticalConveyConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getVerticalConvey().isSupplyCurrentLimitEnable();
        verticalConveyConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getVerticalConvey().isStatorCurrentLimitEnable();
        verticalConveyConfiguration.CurrentLimits.SupplyCurrentLimit = config.getVerticalConvey().getSupplyCurrentLimit();
        verticalConveyConfiguration.CurrentLimits.StatorCurrentLimit = config.getVerticalConvey().getStatorCurrentLimit();

        verticalConveyConfiguration.Slot0 = new ConfigureSlot0Gains(
            config.getVerticalConvey().getMotorGains().getKP(),
            config.getVerticalConvey().getMotorGains().getKI(),
            config.getVerticalConvey().getMotorGains().getKD(),
            config.getVerticalConvey().getMotorGains().getKV(),
            config.getVerticalConvey().getMotorGains().getKS()
        );

        verticalConveyConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        verticalConveyConfiguration.Feedback.RotorToSensorRatio = 1.0;
        verticalConveyConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.VERTICAL_CONVEY_GEAR_RATIO;

        verticalConvey.getConfigurator().apply(verticalConveyConfiguration);

        // Simulation Logic
        if (Utils.isSimulation()) {
            horizontalConveySim = new DCMotorSim(
                ShooterSubsystemConstants.HORIZONTAL_CONVEY_MODEL,
                ShooterSubsystemConstants.HORIZONTAL_CONVEY_MOTOR.getMotor()
            );
            verticalConveySim = new DCMotorSim(
                ShooterSubsystemConstants.VERTICAL_CONVEY_MODEL,
                ShooterSubsystemConstants.VERTICAL_CONVEY_MOTOR.getMotor()
            );

            var horizontalConveySimState = horizontalConvey.getSimState();
            horizontalConveySimState.Orientation = ChassisReference.CounterClockwise_Positive;
            horizontalConveySimState.setMotorType(ShooterSubsystemConstants.HORIZONTAL_CONVEY_MOTOR.getSimType());
            var verticalConveySimState = verticalConvey.getSimState();
            verticalConveySimState.Orientation = ChassisReference.CounterClockwise_Positive;
            verticalConveySimState.setMotorType(ShooterSubsystemConstants.VERTICAL_CONVEY_MOTOR.getSimType());
        }

        // Signals Initialization
        horizontalConveyAngularSpeedRPS = horizontalConvey.getVelocity();
        horizontalConveyAppliedVolts = horizontalConvey.getMotorVoltage();
        horizontalConveySupplyCurrentAmps = horizontalConvey.getSupplyCurrent();
        horizontalConveyStatorCurrentAmps = horizontalConvey.getStatorCurrent();
        horizontalConveyTemperatureC = horizontalConvey.getDeviceTemp();
        verticalConveyAngularSpeedRPS = verticalConvey.getVelocity();
        verticalConveyAppliedVolts = verticalConvey.getMotorVoltage();
        verticalConveySupplyCurrentAmps = verticalConvey.getSupplyCurrent();
        verticalConveyStatorCurrentAmps = verticalConvey.getStatorCurrent();
        verticalConveyTemperatureC = verticalConvey.getDeviceTemp();
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        inputs.horizontalConveyAngularSpeedRadPerSec = Units.rotationsToRadians(horizontalConveyAngularSpeedRPS.getValueAsDouble());
        inputs.horizontalConveyAppliedVolts = horizontalConveyAppliedVolts.getValueAsDouble();
        inputs.horizontalConveySupplyCurrentAmps = horizontalConveySupplyCurrentAmps.getValueAsDouble();
        inputs.horizontalConveyStatorCurrentAmps = horizontalConveyStatorCurrentAmps.getValueAsDouble();
        inputs.horizontalConveyTemperatureC = horizontalConveyTemperatureC.getValueAsDouble();
        inputs.verticalConveyAngularSpeedRadPerSec = Units.rotationsToRadians(verticalConveyAngularSpeedRPS.getValueAsDouble());
        inputs.verticalConveyAppliedVolts = verticalConveyAppliedVolts.getValueAsDouble();
        inputs.verticalConveySupplyCurrentAmps = verticalConveySupplyCurrentAmps.getValueAsDouble();
        inputs.verticalConveyStatorCurrentAmps = verticalConveyStatorCurrentAmps.getValueAsDouble();
        inputs.verticalConveyTemperatureC = verticalConveyTemperatureC.getValueAsDouble();
    }

    @Override
    public void updateSimState() {
        this.updateSim(ShooterSubsystemConstants.UPDATE_SIM_INTERVAL_SEC, RobotController.getBatteryVoltage());
    }

    public void updateSim(double dtSeconds, double supplyVoltage) {
        // horizontal convey simulation update
        var horizontalConveySimState = horizontalConvey.getSimState();
        horizontalConveySimState.setSupplyVoltage(supplyVoltage);
        var horizontalConveyMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(horizontalConvey, horizontalConveySimState, horizontalConveySim);
        horizontalConveySim.setInputVoltage(horizontalConveyMotorVoltage.in(Volts));
        horizontalConveySim.update(dtSeconds);
        horizontalConveySimState.setRotorVelocity(Units.radiansToRotations(
            horizontalConveySim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.HORIZONTAL_CONVEY_GEAR_RATIO);
        horizontalConveySimState.setRawRotorPosition(Units.radiansToRotations(
            horizontalConveySim.getAngularPositionRad()) * ShooterSubsystemConstants.HORIZONTAL_CONVEY_GEAR_RATIO);
        horizontalConveySimState.setRotorAcceleration(Units.radiansToRotations(
            horizontalConveySim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.HORIZONTAL_CONVEY_GEAR_RATIO);
        
        // vertical convey simulation update
        var verticalConveySimState = verticalConvey.getSimState();
        verticalConveySimState.setSupplyVoltage(supplyVoltage);
        var verticalConveyMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(verticalConvey, verticalConveySimState, verticalConveySim);
        verticalConveySim.setInputVoltage(verticalConveyMotorVoltage.in(Volts));
        verticalConveySim.update(dtSeconds);
        verticalConveySimState.setRotorVelocity(Units.radiansToRotations(
            verticalConveySim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.VERTICAL_CONVEY_GEAR_RATIO);
        verticalConveySimState.setRawRotorPosition(Units.radiansToRotations(
            verticalConveySim.getAngularPositionRad()) * ShooterSubsystemConstants.VERTICAL_CONVEY_GEAR_RATIO);
        verticalConveySimState.setRotorAcceleration(Units.radiansToRotations(
            verticalConveySim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.VERTICAL_CONVEY_GEAR_RATIO);
    }

    @Override
    public void setHorizontalConveyTargetSpeedRadPerSec(double speed) {
        horizontalConvey.setControl(horizontalConveyVelocityRequest.withVelocity(Units.radiansToRotations(speed)));
    }

    @Override
    public void setHorizontalConveyVoltage(double voltage) {
        horizontalConvey.setControl(Phoenix6Util.voltageControlLimit(horizontalConveyVoltageRequest, voltage));
    }

    @Override
    public void setVerticalConveyTargetSpeedRadPerSec(double speed) {
        verticalConvey.setControl(verticalConveyVelocityRequest.withVelocity(Units.radiansToRotations(speed)));
    }

    @Override
    public void setVerticalConveyVoltage(double voltage) {
        verticalConvey.setControl(Phoenix6Util.voltageControlLimit(verticalConveyVoltageRequest, voltage));
    }

    @Override
    public void refreshData() {
        BaseStatusSignal.refreshAll(
            horizontalConveyAngularSpeedRPS,
            horizontalConveyAppliedVolts,
            horizontalConveySupplyCurrentAmps,
            horizontalConveyStatorCurrentAmps,
            horizontalConveyTemperatureC,
            verticalConveyAngularSpeedRPS,
            verticalConveyAppliedVolts,
            verticalConveySupplyCurrentAmps,
            verticalConveyStatorCurrentAmps,
            verticalConveyTemperatureC
        );
    }
}
