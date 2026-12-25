package org.ckrobotics.robot.subsystems.climb_template.climb;

import org.ckrobotics.robot.subsystems.climb_template.ClimbSubsystemConfig;
import org.ckrobotics.robot.subsystems.climb_template.ClimbSubsystemConstants;
import org.unicore.lib.util.CanDeviceId;
import org.unicore.lib.util.ConfigureSlot0Gains;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.phoenix6.Phoenix6Util;
import org.unicore.lib.util.phoenix6.TalonFXFactory;
import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

public class ClimbIOTalonFX implements ClimbIO {
    private final TalonFX climb;

    private final StatusSignal<Angle> climbPosition;
    private final StatusSignal<Current> climbSupplyCurrent;
    private final StatusSignal<Current> climbStatorCurrent;
    private final StatusSignal<Temperature> climbTemperature;
   
    // climb
    private ElevatorSim climbSim; 
    private final VoltageOut climbVoltageRequest = new VoltageOut(0.0);
    private final PositionVoltage climbPositionRequest = new PositionVoltage(0.0);

    public ClimbIOTalonFX(String paramFileName) {
        var climbConfig = new ParamsLoader<>(paramFileName, ClimbSubsystemConfig.class)
                                .getConfig().getClimbConfig();
        var config = climbConfig.getClimbIOConfig();

        // 2. Initialize Hardware
        climb = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getClimb().getMotorID(), climbConfig.getCanBus()));

        TalonFXConfiguration configuration = new TalonFXConfiguration();

        // TalonFX Config
        configuration.MotorOutput.NeutralMode = config.getClimb().getNeutralMode();
        configuration.CurrentLimits.SupplyCurrentLimitEnable = config.getClimb().isSupplyCurrentLimitEnable();
        configuration.CurrentLimits.StatorCurrentLimitEnable = config.getClimb().isStatorCurrentLimitEnable();
        configuration.CurrentLimits.SupplyCurrentLimit = config.getClimb().getSupplyCurrentLimit();
        configuration.CurrentLimits.StatorCurrentLimit = config.getClimb().getStatorCurrentLimit();
        configuration.MotorOutput.Inverted = config.getClimb().getMotorInverted();

        // Feedback Config
        configuration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        configuration.Feedback.RotorToSensorRatio = 1.0;
        configuration.Feedback.SensorToMechanismRatio =
            ClimbSubsystemConstants.CLIMB_GEAR_RATIO / ClimbSubsystemConstants.DRUM_CIRCUMFERENCE; // Rotations to Meters

        // PID Gains
        configuration.Slot0 = new ConfigureSlot0Gains(
            config.getClimb().getMotorGains().getKP(),
            config.getClimb().getMotorGains().getKI(),
            config.getClimb().getMotorGains().getKD(),
            config.getClimb().getMotorGains().getKV(),
            config.getClimb().getMotorGains().getKS()
        );

        climb.getConfigurator().apply(configuration);

        // Simulation Setup
        if (Utils.isSimulation()) {
            climbSim = new ElevatorSim(
                ClimbSubsystemConstants.CLIMB_MOTOR.getMotor(),
                ClimbSubsystemConstants.CLIMB_GEAR_RATIO,
                ClimbSubsystemConstants.LOADING_MASS_KG,
                ClimbSubsystemConstants.DRUM_RADIUS_METERS,
                ClimbSubsystemConstants.MIN_CLIMB_HEIGHT_METERS,    // Min height (meters)
                ClimbSubsystemConstants.MAX_CLIMB_HEIGHT_METERS,    // Max height (meters) - adjust as needed
                true,   // Simulate Gravity
                0.0     // Starting height
            );

            var climbSimState = climb.getSimState();
            climbSimState.Orientation = ChassisReference.CounterClockwise_Positive;
            climbSimState.setMotorType(ClimbSubsystemConstants.CLIMB_MOTOR.getSimType());
        }

        // Initialize Signals
        climbPosition = climb.getPosition();
        climbSupplyCurrent = climb.getSupplyCurrent();
        climbStatorCurrent = climb.getStatorCurrent();
        climbTemperature = climb.getDeviceTemp();
    }

    @Override
    public void updateInputs(ClimbIOInputs inputs) {
        inputs.climbPositionInMeters = climbPosition.getValueAsDouble();
        inputs.climbSupplyCurrentAmps = climbSupplyCurrent.getValueAsDouble();
        inputs.climbStatorCurrentAmps = climbStatorCurrent.getValueAsDouble();
        inputs.climbTemperatureC = climbTemperature.getValueAsDouble();
    }

    @Override
    public void updateSimState() {
        this.updateSim(ClimbSubsystemConstants.UPDATE_SIM_INTERVAL_SEC, RobotController.getBatteryVoltage());
    }

    public void updateSim(double dtSeconds, double supplyVoltage) {
        var climbSimState = climb.getSimState();
        climbSimState.setSupplyVoltage(supplyVoltage);
        var climbMotorVoltage = climbSimState.getMotorVoltageMeasure();
        climbSim.setInputVoltage(climbMotorVoltage.in(Volts));
        climbSim.update(dtSeconds);
        climbSimState.setRawRotorPosition(
            (climbSim.getPositionMeters() / ClimbSubsystemConstants.DRUM_CIRCUMFERENCE) * ClimbSubsystemConstants.CLIMB_GEAR_RATIO);
        climbSimState.setRotorVelocity(
            (climbSim.getVelocityMetersPerSecond() / ClimbSubsystemConstants.DRUM_CIRCUMFERENCE) * ClimbSubsystemConstants.CLIMB_GEAR_RATIO);
    }

    @Override
    public void resetClimbPositionInMeters(double positionInMeters) {
        climb.setPosition(positionInMeters);
        if (Utils.isSimulation()) climbSim.setState(positionInMeters, 0.0);
    }

    @Override
    public void setClimbVoltage(double voltage) {
        climb.setControl(Phoenix6Util.voltageControlLimit(climbVoltageRequest, voltage));
    }

    @Override
    public void setClimbTargetPositionInMeters(double positionInMeters) {
        climb.setControl(climbPositionRequest.withPosition(positionInMeters));
    }

    @Override
    public void setNeutralMode(NeutralModeValue neutralMode) {
        climb.setNeutralMode(neutralMode);
    }

    @Override
    public void refreshData() {
        BaseStatusSignal.refreshAll(
            climbPosition,
            climbSupplyCurrent,
            climbStatorCurrent,
            climbTemperature
        );
    }
}