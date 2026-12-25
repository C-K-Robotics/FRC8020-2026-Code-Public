package org.ckrobotics.robot.subsystems.shooter_template.shooter;

import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConfig;
import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConstants;
import org.littletonrobotics.junction.Logger;
import org.unicore.lib.util.CanDeviceId;
import org.unicore.lib.util.ConfigureSlot0Gains;
import org.unicore.lib.util.ParamsLoader;
import org.unicore.lib.util.phoenix6.Phoenix6Util;
import org.unicore.lib.util.phoenix6.TalonFXFactory;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.ChassisReference;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class ShooterIOTalonFX implements ShooterIO {
    private final TalonFX trigger;
    private final TalonFX turret;
    private final TalonFX pitch;
    private final TalonFX shooterUp;
    private final TalonFX shooterDown;
    private DCMotorSim triggerSim;
    private DCMotorSim turretSim;
    private SingleJointedArmSim pitchSim; // Pitch is modeled as a single jointed arm
    private DCMotorSim shooterUpSim;
    private DCMotorSim shooterDownSim;

    // Trigger Signals
    private final StatusSignal<AngularVelocity> triggerAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> triggerAppliedVolts;
    private final StatusSignal<Current> triggerSupplyCurrentAmps;
    private final StatusSignal<Current> triggerStatorCurrentAmps;
    private final StatusSignal<Temperature> triggerTemperatureC;
    // Turret Signals
    private final StatusSignal<Angle> turretAngleRot;
    private final StatusSignal<AngularVelocity> turretAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> turretAppliedVolts;
    private final StatusSignal<Current> turretSupplyCurrentAmps;
    private final StatusSignal<Current> turretStatorCurrentAmps;
    private final StatusSignal<Temperature> turretTemperatureC;
    // Pitch Signals
    private final StatusSignal<Angle> pitchAngleRot;
    private final StatusSignal<AngularVelocity> pitchAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> pitchAppliedVolts;
    private final StatusSignal<Current> pitchSupplyCurrentAmps;
    private final StatusSignal<Current> pitchStatorCurrentAmps;
    private final StatusSignal<Temperature> pitchTemperatureC;
    // shooterUp Signals
    private final StatusSignal<AngularVelocity> shooterUpAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> shooterUpAppliedVolts;
    private final StatusSignal<Current> shooterUpSupplyCurrentAmps;
    private final StatusSignal<Current> shooterUpStatorCurrentAmps;
    private final StatusSignal<Temperature> shooterUpTemperatureC;
    // shooterDown Signals
    private final StatusSignal<AngularVelocity> shooterDownAngularSpeedRPS;  // Rotation per second
    private final StatusSignal<Voltage> shooterDownAppliedVolts;
    private final StatusSignal<Current> shooterDownSupplyCurrentAmps;
    private final StatusSignal<Current> shooterDownStatorCurrentAmps;
    private final StatusSignal<Temperature> shooterDownTemperatureC;

    private final PositionVoltage turretPositionRequest = new PositionVoltage(0).withSlot(0);
    private final PositionVoltage pitchPositionRequest = new PositionVoltage(0).withSlot(0);

    private final VelocityVoltage triggerVelocityRequest = new VelocityVoltage(0).withSlot(0);
    private final VelocityVoltage shooterUpVelocityRequest = new VelocityVoltage(0).withSlot(0);

    private final VoltageOut triggerVoltageRequest = new VoltageOut(0);
    private final VoltageOut turretVoltageRequest = new VoltageOut(0);
    private final VoltageOut pitchVoltageRequest = new VoltageOut(0);
    private final VoltageOut shooterUpVoltageRequest = new VoltageOut(0);

    private TalonFXConfiguration triggerConfiguration = new TalonFXConfiguration();
    private TalonFXConfiguration turretConfiguration = new TalonFXConfiguration();
    private TalonFXConfiguration pitchConfiguration = new TalonFXConfiguration();
    private TalonFXConfiguration shooterUpConfiguration = new TalonFXConfiguration();
    private TalonFXConfiguration shooterDownConfiguration = new TalonFXConfiguration();

    private final ConfigureSlot0Gains turretGains;
    private final ConfigureSlot0Gains pitchGains;

    public ShooterIOTalonFX(String paramFileName) {
        var shooterConfig = new ParamsLoader<>(paramFileName, ShooterSubsystemConfig.class)
                            .getConfig().getShooterConfig();
        var config = shooterConfig.getShooterIOConfig();

        trigger = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getTrigger().getMotorID(), shooterConfig.getCanBus()));
        turret = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getTurret().getMotorID(), shooterConfig.getCanBus()));
        pitch = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getPitch().getMotorID(), shooterConfig.getCanBus()));
        shooterUp = TalonFXFactory.createDefaultTalon(
            new CanDeviceId(config.getShooterUp().getMotorID(), shooterConfig.getCanBus()));
        shooterDown = TalonFXFactory.createPermanentFollowerTalon(
            new CanDeviceId((config.getShooterDown().getMotorID())), new CanDeviceId(config.getShooterUp().getMotorID()), MotorAlignmentValue.Aligned);

        // Trigger Configuration
        triggerConfiguration.MotorOutput.NeutralMode = config.getTrigger().getNeutralMode();
        triggerConfiguration.MotorOutput.Inverted = config.getTrigger().getMotorInverted();
        triggerConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getTrigger().isSupplyCurrentLimitEnable();
        triggerConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getTrigger().isStatorCurrentLimitEnable();
        triggerConfiguration.CurrentLimits.SupplyCurrentLimit = config.getTrigger().getSupplyCurrentLimit();
        triggerConfiguration.CurrentLimits.StatorCurrentLimit = config.getTrigger().getStatorCurrentLimit();

        triggerConfiguration.Slot0 = new ConfigureSlot0Gains(
            config.getTrigger().getMotorGains().getKP(),
            config.getTrigger().getMotorGains().getKI(),
            config.getTrigger().getMotorGains().getKD(),
            config.getTrigger().getMotorGains().getKV(),
            config.getTrigger().getMotorGains().getKS()
        );

        triggerConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        triggerConfiguration.Feedback.RotorToSensorRatio = 1.0;
        triggerConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.TRIGGER_GEAR_RATIO;

        trigger.getConfigurator().apply(triggerConfiguration);

        // Turret Configuration
        turretConfiguration.MotorOutput.NeutralMode = config.getTurret().getNeutralMode();
        turretConfiguration.MotorOutput.Inverted = config.getTurret().getMotorInverted();
        turretConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getTurret().isSupplyCurrentLimitEnable();
        turretConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getTurret().isStatorCurrentLimitEnable();
        turretConfiguration.CurrentLimits.SupplyCurrentLimit = config.getTurret().getSupplyCurrentLimit();
        turretConfiguration.CurrentLimits.StatorCurrentLimit = config.getTurret().getStatorCurrentLimit();
        turretConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        turretConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        turretConfiguration.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 
            Units.radiansToRotations(ShooterSubsystemConstants.MAX_TURRET_ROTATION_RADIANS);
        turretConfiguration.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 
            Units.radiansToRotations(ShooterSubsystemConstants.MIN_TURRET_ROTATION_RADIANS);

        turretGains = new ConfigureSlot0Gains(
            config.getTurret().getMotorGains().getKP(),
            config.getTurret().getMotorGains().getKI(),
            config.getTurret().getMotorGains().getKD(),
            config.getTurret().getMotorGains().getKV(),
            config.getTurret().getMotorGains().getKS()
        );
        turretConfiguration.Slot0 = turretGains;

        turretConfiguration.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
        turretConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        turretConfiguration.Feedback.RotorToSensorRatio = 1.0;
        turretConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.TURRET_GEAR_RATIO;

        turret.getConfigurator().apply(turretConfiguration);

        // Pitch Configuration
        pitchConfiguration.MotorOutput.NeutralMode = config.getPitch().getNeutralMode();
        pitchConfiguration.MotorOutput.Inverted = config.getPitch().getMotorInverted();
        pitchConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getPitch().isSupplyCurrentLimitEnable();
        pitchConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getPitch().isStatorCurrentLimitEnable();
        pitchConfiguration.CurrentLimits.SupplyCurrentLimit = config.getPitch().getSupplyCurrentLimit();
        pitchConfiguration.CurrentLimits.StatorCurrentLimit = config.getPitch().getStatorCurrentLimit();
        pitchConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pitchConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        pitchConfiguration.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 
            Units.radiansToRotations(Math.PI/2 - ShooterSubsystemConstants.MIN_PITCH_ELEVATION_RADIANS);
        pitchConfiguration.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 
            Units.radiansToRotations(Math.PI/2 - ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS);

        pitchGains = new ConfigureSlot0Gains(
            config.getPitch().getMotorGains().getKP(),
            config.getPitch().getMotorGains().getKI(),
            config.getPitch().getMotorGains().getKD(),
            config.getPitch().getMotorGains().getKV(),
            config.getPitch().getMotorGains().getKS(),
            config.getPitch().getMotorGains().getKG()
        );
        pitchConfiguration.Slot0 = pitchGains;

        pitchConfiguration.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        pitchConfiguration.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
        pitchConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        pitchConfiguration.Feedback.RotorToSensorRatio = 1.0;
        pitchConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.PITCH_GEAR_RATIO;

        pitch.getConfigurator().apply(pitchConfiguration);

        // shooterUp Configuration
        shooterUpConfiguration.MotorOutput.NeutralMode = config.getShooterUp().getNeutralMode();
        shooterUpConfiguration.MotorOutput.Inverted = config.getShooterUp().getMotorInverted();
        shooterUpConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getShooterUp().isSupplyCurrentLimitEnable();
        shooterUpConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getShooterUp().isStatorCurrentLimitEnable();
        shooterUpConfiguration.CurrentLimits.SupplyCurrentLimit = config.getShooterUp().getSupplyCurrentLimit();
        shooterUpConfiguration.CurrentLimits.StatorCurrentLimit = config.getShooterUp().getStatorCurrentLimit();

        shooterUpConfiguration.Slot0 = new ConfigureSlot0Gains(
            config.getShooterUp().getMotorGains().getKP(),
            config.getShooterUp().getMotorGains().getKI(),
            config.getShooterUp().getMotorGains().getKD(),
            config.getShooterUp().getMotorGains().getKV(),
            config.getShooterUp().getMotorGains().getKS()
        );

        shooterUpConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        shooterUpConfiguration.Feedback.RotorToSensorRatio = 1.0;
        shooterUpConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.SHOOTER_GEAR_RATIO;

        shooterUp.getConfigurator().apply(shooterUpConfiguration);

        // shooterDown Configuration
        shooterDownConfiguration.MotorOutput.NeutralMode = config.getShooterDown().getNeutralMode();
        shooterDownConfiguration.CurrentLimits.SupplyCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getShooterDown().isSupplyCurrentLimitEnable();
        shooterDownConfiguration.CurrentLimits.StatorCurrentLimitEnable = 
            Utils.isSimulation() ? false : config.getShooterDown().isStatorCurrentLimitEnable();
        shooterDownConfiguration.CurrentLimits.SupplyCurrentLimit = config.getShooterDown().getSupplyCurrentLimit();
        shooterDownConfiguration.CurrentLimits.StatorCurrentLimit = config.getShooterDown().getStatorCurrentLimit();

        shooterDownConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        shooterDownConfiguration.Feedback.RotorToSensorRatio = 1.0;
        shooterDownConfiguration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.SHOOTER_GEAR_RATIO;

        shooterDown.getConfigurator().apply(shooterDownConfiguration);

        // Simulation Logic for Shooter
        if (Utils.isSimulation()) {
            triggerSim = new DCMotorSim(ShooterSubsystemConstants.TRIGGER_MODEL,
                                         ShooterSubsystemConstants.TRIGGER_MOTOR.getMotor());
            turretSim = new DCMotorSim(ShooterSubsystemConstants.TURRET_MODEL,
                                       ShooterSubsystemConstants.TURRET_MOTOR.getMotor());
            pitchSim = new SingleJointedArmSim(ShooterSubsystemConstants.PITCH_MODEL,
                                               ShooterSubsystemConstants.PITCH_MOTOR.getMotor(),
                                               ShooterSubsystemConstants.PITCH_GEAR_RATIO,
                                               ShooterSubsystemConstants.PITCH_EFFECTIVE_ARM_LENGTH_METERS,
                                               Math.PI/2 - ShooterSubsystemConstants.MAX_PITCH_ELEVATION_RADIANS,
                                               Math.PI/2 - ShooterSubsystemConstants.MIN_PITCH_ELEVATION_RADIANS,
                                               true,
                                               Math.PI/2 - ShooterSubsystemConstants.PITCH_ELEVATION_HOME_RADIANS);
            shooterUpSim = new DCMotorSim(ShooterSubsystemConstants.SHOOTER_MODEL,
                                         ShooterSubsystemConstants.SHOOTER_MOTOR.getMotor());
            
            shooterDownSim = new DCMotorSim(ShooterSubsystemConstants.SHOOTER_MODEL,
                                         ShooterSubsystemConstants.SHOOTER_MOTOR.getMotor());

            var triggerSimState = trigger.getSimState();
            triggerSimState.Orientation = ChassisReference.CounterClockwise_Positive;
            triggerSimState.setMotorType(ShooterSubsystemConstants.TRIGGER_MOTOR.getSimType());
            var turretSimState = turret.getSimState();
            turretSimState.Orientation = ChassisReference.Clockwise_Positive;
            turretSimState.setMotorType(ShooterSubsystemConstants.TURRET_MOTOR.getSimType());
            var pitchSimState = pitch.getSimState();
            pitchSimState.Orientation = ChassisReference.Clockwise_Positive;
            pitchSimState.setMotorType(ShooterSubsystemConstants.PITCH_MOTOR.getSimType());
            var shooterUpSimState = shooterUp.getSimState();
            shooterUpSimState.Orientation = ChassisReference.Clockwise_Positive;
            shooterUpSimState.setMotorType(ShooterSubsystemConstants.SHOOTER_MOTOR.getSimType());
            var shooterDownSimState = shooterDown.getSimState();
            shooterDownSimState.Orientation = ChassisReference.Clockwise_Positive;
            shooterDownSimState.setMotorType(ShooterSubsystemConstants.SHOOTER_MOTOR.getSimType());
        }

        // Signals Initialization
        triggerAngularSpeedRPS = trigger.getVelocity();
        triggerAppliedVolts = trigger.getMotorVoltage();
        triggerSupplyCurrentAmps = trigger.getSupplyCurrent();
        triggerStatorCurrentAmps = trigger.getStatorCurrent();
        triggerTemperatureC = trigger.getDeviceTemp();
        turretAngleRot = turret.getPosition();
        turretAngularSpeedRPS = turret.getVelocity();
        turretAppliedVolts = turret.getMotorVoltage();
        turretSupplyCurrentAmps = turret.getSupplyCurrent();
        turretStatorCurrentAmps = turret.getStatorCurrent();
        turretTemperatureC = turret.getDeviceTemp();
        pitchAngleRot = pitch.getPosition();
        pitchAngularSpeedRPS = pitch.getVelocity();
        pitchAppliedVolts = pitch.getMotorVoltage();
        pitchSupplyCurrentAmps = pitch.getSupplyCurrent();
        pitchStatorCurrentAmps = pitch.getStatorCurrent();
        pitchTemperatureC = pitch.getDeviceTemp();
        shooterUpAngularSpeedRPS = shooterUp.getVelocity();
        shooterUpAppliedVolts = shooterUp.getMotorVoltage();
        shooterUpSupplyCurrentAmps = shooterUp.getSupplyCurrent();
        shooterUpStatorCurrentAmps = shooterUp.getStatorCurrent();
        shooterUpTemperatureC = shooterUp.getDeviceTemp();
        shooterDownAngularSpeedRPS = shooterDown.getVelocity();
        shooterDownAppliedVolts = shooterDown.getMotorVoltage();
        shooterDownSupplyCurrentAmps = shooterDown.getSupplyCurrent();
        shooterDownStatorCurrentAmps = shooterDown.getStatorCurrent();
        shooterDownTemperatureC = shooterDown.getDeviceTemp();
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        inputs.triggerAngularSpeedRadPerSec = Units.rotationsToRadians(triggerAngularSpeedRPS.getValueAsDouble());
        inputs.triggerAppliedVolts = triggerAppliedVolts.getValueAsDouble();
        inputs.triggerSupplyCurrentAmps = triggerSupplyCurrentAmps.getValueAsDouble();
        inputs.triggerStatorCurrentAmps = triggerStatorCurrentAmps.getValueAsDouble();
        inputs.triggerTemperatureC = triggerTemperatureC.getValueAsDouble();
        inputs.turretAngleRad = Units.rotationsToRadians(turretAngleRot.getValueAsDouble());
        inputs.turretAngularSpeedRadPerSec = Units.rotationsToRadians(turretAngularSpeedRPS.getValueAsDouble());
        inputs.turretAppliedVolts = turretAppliedVolts.getValueAsDouble();
        inputs.turretSupplyCurrentAmps = turretSupplyCurrentAmps.getValueAsDouble();
        inputs.turretStatorCurrentAmps = turretStatorCurrentAmps.getValueAsDouble();
        inputs.turretTemperatureC = turretTemperatureC.getValueAsDouble();
        inputs.pitchElevationAngleRad = Math.PI/2 - Units.rotationsToRadians(pitchAngleRot.getValueAsDouble());
        inputs.pitchElevationAngularSpeedRadPerSec = -Units.rotationsToRadians(pitchAngularSpeedRPS.getValueAsDouble());
        inputs.pitchAppliedVolts = pitchAppliedVolts.getValueAsDouble();
        inputs.pitchSupplyCurrentAmps = pitchSupplyCurrentAmps.getValueAsDouble();
        inputs.pitchStatorCurrentAmps = pitchStatorCurrentAmps.getValueAsDouble();
        inputs.pitchTemperatureC = pitchTemperatureC.getValueAsDouble();
        inputs.shooterUpAngularSpeedRadPerSec = Units.rotationsToRadians(shooterUpAngularSpeedRPS.getValueAsDouble());
        inputs.shooterUpAppliedVolts = shooterUpAppliedVolts.getValueAsDouble();
        inputs.shooterUpSupplyCurrentAmps = shooterUpSupplyCurrentAmps.getValueAsDouble();
        inputs.shooterUpStatorCurrentAmps = shooterUpStatorCurrentAmps.getValueAsDouble();
        inputs.shooterUpTemperatureC = shooterUpTemperatureC.getValueAsDouble();
        inputs.shooterDownAngularSpeedRadPerSec = Units.rotationsToRadians(shooterDownAngularSpeedRPS.getValueAsDouble());
        inputs.shooterDownAppliedVolts = shooterDownAppliedVolts.getValueAsDouble();
        inputs.shooterDownSupplyCurrentAmps = shooterDownSupplyCurrentAmps.getValueAsDouble();
        inputs.shooterDownStatorCurrentAmps = shooterDownStatorCurrentAmps.getValueAsDouble();
        inputs.shooterDownTemperatureC = shooterDownTemperatureC.getValueAsDouble();
    }

    @Override
    public void updateSimState() {
        this.updateSim(ShooterSubsystemConstants.UPDATE_SIM_INTERVAL_SEC, RobotController.getBatteryVoltage());
    }

    public void updateSim(double dtSeconds, double supplyVoltage) {
        // trigger simulation update
        var triggerSimState = trigger.getSimState();
        triggerSimState.setSupplyVoltage(supplyVoltage);
        var triggerMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(trigger, triggerSimState, triggerSim);
        triggerSim.setInputVoltage(triggerMotorVoltage.in(Volts));
        triggerSim.update(dtSeconds);
        triggerSimState.setRotorVelocity(Units.radiansToRotations(
            triggerSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.TRIGGER_GEAR_RATIO);
        triggerSimState.setRawRotorPosition(Units.radiansToRotations(
            triggerSim.getAngularPositionRad()) * ShooterSubsystemConstants.TRIGGER_GEAR_RATIO);
        triggerSimState.setRotorAcceleration(Units.radiansToRotations(
            triggerSim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.TRIGGER_GEAR_RATIO);

        // turret simulation update
        var turretSimState = turret.getSimState();
        turretSimState.setSupplyVoltage(supplyVoltage);
        var turretMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(turret, turretSimState, turretSim);
        turretSim.setInputVoltage(turretMotorVoltage.in(Volts));
        turretSim.update(dtSeconds);
        turretSimState.setRotorVelocity(
            Units.radiansToRotations(turretSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.TURRET_GEAR_RATIO);
        turretSimState.setRawRotorPosition(
            Units.radiansToRotations(turretSim.getAngularPositionRad()) * ShooterSubsystemConstants.TURRET_GEAR_RATIO);
        turretSimState.setRotorAcceleration(
            Units.radiansToRotations(turretSim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.TURRET_GEAR_RATIO);

        // pitch simulation update (Model as single jointed arm)
        var pitchSimState = pitch.getSimState();
        pitchSimState.setSupplyVoltage(supplyVoltage);
        var pitchMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(pitch, pitchSimState, pitchSim);
        pitchSim.setInputVoltage(pitchMotorVoltage.in(Volts));
        pitchSim.update(dtSeconds);
        pitchSimState.setRotorVelocity(
            Units.radiansToRotations(pitchSim.getVelocityRadPerSec()) * ShooterSubsystemConstants.PITCH_GEAR_RATIO);
        pitchSimState.setRawRotorPosition(
            Units.radiansToRotations(pitchSim.getAngleRads()) * ShooterSubsystemConstants.PITCH_GEAR_RATIO);

        // shooterUp simulation update
        var shooterUpSimState = shooterUp.getSimState();
        shooterUpSimState.setSupplyVoltage(supplyVoltage);
        var shooterUpMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(shooterUp, shooterUpSimState, shooterUpSim);
        shooterUpSim.setInputVoltage(shooterUpMotorVoltage.in(Volts));
        shooterUpSim.update(dtSeconds);
        shooterUpSimState.setRotorVelocity(
            Units.radiansToRotations(shooterUpSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
        shooterUpSimState.setRawRotorPosition(
            Units.radiansToRotations(shooterUpSim.getAngularPositionRad()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
        shooterUpSimState.setRotorAcceleration(
            Units.radiansToRotations(shooterUpSim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
        
        // shooterDown simulation update
        var shooterDownSimState = shooterDown.getSimState();
        shooterDownSimState.setSupplyVoltage(supplyVoltage);
        var shooterDownMotorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(shooterDown, shooterDownSimState, shooterDownSim);
        shooterDownSim.setInputVoltage(shooterDownMotorVoltage.in(Volts));
        shooterDownSim.update(dtSeconds);
        shooterDownSimState.setRotorVelocity(
            Units.radiansToRotations(shooterDownSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
        shooterDownSimState.setRawRotorPosition(
            Units.radiansToRotations(shooterDownSim.getAngularPositionRad()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
        shooterDownSimState.setRotorAcceleration(
            Units.radiansToRotations(shooterDownSim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.SHOOTER_GEAR_RATIO);
    }

    @Override
    public void setTriggerTargetSpeedRadPerSec(double speed) {
        trigger.setControl(triggerVelocityRequest
            .withVelocity(Units.radiansToRotations(speed)));
    }

    @Override
    public void setShooterTargetSpeedRadPerSec(double speed) {
        shooterUp.setControl(shooterUpVelocityRequest
            .withVelocity(Units.radiansToRotations(speed)));
        Logger.recordOutput("Subsystems/Shooter/ShooterTargetSpeed", speed);
    }

    @Override
    public void setTurretTargetAngle(Rotation2d angle, AngularVelocity angularVelocity, Rotation2d currentAngle) {
        var adjustedTarget =
            ShooterSubsystemConstants.calculateAdjustedTargetBasedOnSoftLimits(angle.getRadians(), angularVelocity.in(RadiansPerSecond), currentAngle.getRadians());
        turret.setControl(turretPositionRequest
            .withPosition(Units.radiansToRotations(adjustedTarget.angleRad()))
            .withVelocity(RadiansPerSecond.of(adjustedTarget.speedRadiansPerSecond())));
        Logger.recordOutput("Subsystems/Shooter/TurretTarget", adjustedTarget);
    }

    @Override
    public void setPitchTargetElevationAngle(Rotation2d angle, AngularVelocity angularVelocity) {
        pitch.setControl(pitchPositionRequest
            .withPosition(Units.radiansToRotations(Math.PI/2 - angle.getRadians()))
            .withVelocity(angularVelocity));
        Logger.recordOutput("Subsystems/Shooter/PitchTargetElevationAngle", angle.getRadians());
    }

    @Override
    public void setTriggerVoltage(double voltage) {
        trigger.setControl(Phoenix6Util.voltageControlLimit(triggerVoltageRequest, voltage));
    }

    @Override
    public void setTurretVoltage(double voltage) {
        turret.setControl(Phoenix6Util.voltageControlLimit(turretVoltageRequest, voltage));
    }

    @Override
    public void setPitchElevationVoltage(double voltage) {
        pitch.setControl(Phoenix6Util.voltageControlLimit(pitchVoltageRequest, voltage));
    }

    @Override
    public void setShooterVoltage(double voltage) {
        shooterUp.setControl(Phoenix6Util.voltageControlLimit(shooterUpVoltageRequest, voltage));
    }

    @Override
    public void resetTurretAngle(Rotation2d angle) {
        if (Utils.isSimulation()) {
            turretSim.setState(angle.getRadians(), 0.0);
            turret.getSimState().setRotorVelocity(
                Units.radiansToRotations(turretSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.TURRET_GEAR_RATIO);
            turret.getSimState().setRawRotorPosition(
                Units.radiansToRotations(turretSim.getAngularPositionRad()) * ShooterSubsystemConstants.TURRET_GEAR_RATIO);
        } else {
            turret.setPosition(Units.radiansToRotations(
                angle.getRadians()));
        }
    }

    @Override
    public void resetPitchElevationAngle(Rotation2d angle) {
        if (Utils.isSimulation()) {
            pitchSim.setState(Math.PI/2 - angle.getRadians(), 0.0);
            pitch.getSimState().setRotorVelocity(
                Units.radiansToRotations(pitchSim.getVelocityRadPerSec()) * ShooterSubsystemConstants.PITCH_GEAR_RATIO);
            pitch.getSimState().setRawRotorPosition(
                Units.radiansToRotations(pitchSim.getAngleRads()) * ShooterSubsystemConstants.PITCH_GEAR_RATIO);
        } else {
            pitch.setPosition(Units.radiansToRotations(
                Math.PI/2 - angle.getRadians()));
        }
    }

    @Override
    public ConfigureSlot0Gains getTurretGains() {
        return turretGains;
    }

    @Override
    public ConfigureSlot0Gains getPitchGains() {
        return pitchGains;
    }

    @Override
    public void setShooterNeutralMode(NeutralModeValue neutralMode) {
        shooterUp.setNeutralMode(neutralMode);
        shooterDown.setNeutralMode(neutralMode);
    }

    @Override
    public void refreshData() {
        BaseStatusSignal.refreshAll(
            triggerAngularSpeedRPS,
            triggerAppliedVolts,
            triggerSupplyCurrentAmps,
            triggerStatorCurrentAmps,
            triggerTemperatureC,
            turretAngleRot,
            turretAngularSpeedRPS,
            turretAppliedVolts,
            turretSupplyCurrentAmps,
            turretStatorCurrentAmps,
            turretTemperatureC,
            pitchAngleRot,
            pitchAngularSpeedRPS,
            pitchAppliedVolts,
            pitchSupplyCurrentAmps,
            pitchStatorCurrentAmps,
            pitchTemperatureC,
            shooterUpAngularSpeedRPS,
            shooterUpAppliedVolts,
            shooterUpSupplyCurrentAmps,
            shooterUpStatorCurrentAmps,
            shooterUpTemperatureC,
            shooterDownAngularSpeedRPS,
            shooterDownAppliedVolts,
            shooterDownSupplyCurrentAmps,
            shooterDownStatorCurrentAmps,
            shooterDownTemperatureC
        );
    }
}