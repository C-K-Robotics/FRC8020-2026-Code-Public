// package org.ckrobotics.robot.subsystems.shooter_template.spindexer;

// import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConfig;
// import org.ckrobotics.robot.subsystems.shooter_template.ShooterSubsystemConstants;
// import org.littletonrobotics.junction.LoggedRobot;
// import org.unicore.lib.util.CanDeviceId;
// import org.unicore.lib.util.ConfigureSlot0Gains;
// import org.unicore.lib.util.ParamsLoader;
// import org.unicore.lib.util.phoenix6.Phoenix6Util;
// import org.unicore.lib.util.phoenix6.TalonFXFactory;

// import com.ctre.phoenix6.BaseStatusSignal;
// import com.ctre.phoenix6.StatusSignal;
// import com.ctre.phoenix6.Utils;
// import com.ctre.phoenix6.configs.TalonFXConfiguration;
// import com.ctre.phoenix6.controls.VelocityVoltage;
// import com.ctre.phoenix6.controls.VoltageOut;
// import com.ctre.phoenix6.hardware.TalonFX;
// import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
// import com.ctre.phoenix6.sim.ChassisReference;

// import static edu.wpi.first.units.Units.*;
// import edu.wpi.first.math.util.Units;
// import edu.wpi.first.units.measure.AngularVelocity;
// import edu.wpi.first.units.measure.Current;
// import edu.wpi.first.units.measure.Temperature;
// import edu.wpi.first.units.measure.Voltage;
// import edu.wpi.first.wpilibj.RobotController;
// import edu.wpi.first.wpilibj.simulation.DCMotorSim;

// public class SpindexerIOTalonFX implements SpindexerIO {
//     private final TalonFX spindexer;
//     private DCMotorSim spindexerSim;

//     private final StatusSignal<AngularVelocity> spindexerAngularSpeedRPS;  // Rotation per second
//     private final StatusSignal<Voltage> spindexerAppliedVolts;
//     private final StatusSignal<Current> spindexerSupplyCurrentAmps;
//     private final StatusSignal<Current> spindexerStatorCurrentAmps;
//     private final StatusSignal<Temperature> spindexerTemperatureC;

//     private final VoltageOut spindexerVoltageRequest = new VoltageOut(0.0);
//     private final VelocityVoltage spindexerVelocityRequest = new VelocityVoltage(0.0);

//     public SpindexerIOTalonFX(String paramFileName) {
//         var shooterConfig = new ParamsLoader<>(paramFileName, ShooterSubsystemConfig.class)
//                             .getConfig().getShooterConfig();
//         var config = shooterConfig.getSpindexerIOConfig();
//         spindexer = TalonFXFactory.createDefaultTalon(
//             new CanDeviceId(config.getMotorID(), shooterConfig.getCanBus()));

//         TalonFXConfiguration configuration = new TalonFXConfiguration();
//         configuration.MotorOutput.NeutralMode = config.getNeutralMode();
//         configuration.MotorOutput.Inverted = config.getMotorInverted();
//         configuration.CurrentLimits.SupplyCurrentLimitEnable = 
//             Utils.isSimulation() ? false : config.isSupplyCurrentLimitEnable();
//         configuration.CurrentLimits.StatorCurrentLimitEnable = 
//             Utils.isSimulation() ? false : config.isStatorCurrentLimitEnable();
//         configuration.CurrentLimits.SupplyCurrentLimit = config.getSupplyCurrentLimit();
//         configuration.CurrentLimits.StatorCurrentLimit = config.getStatorCurrentLimit();

//         configuration.Slot0 = new ConfigureSlot0Gains(
//             config.getMotorGains().getKP(),
//             config.getMotorGains().getKI(),
//             config.getMotorGains().getKD(),
//             config.getMotorGains().getKV(),
//             config.getMotorGains().getKS()
//         );

//         configuration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
//         configuration.Feedback.RotorToSensorRatio = 1.0;
//         configuration.Feedback.SensorToMechanismRatio = ShooterSubsystemConstants.SPINDEXER_GEAR_RATIO;

//         spindexer.getConfigurator().apply(configuration);

//         // Simulation Logic
//         if (Utils.isSimulation()) {
//             spindexerSim = new DCMotorSim(
//                 ShooterSubsystemConstants.SPINDEXER_MODEL,
//                 ShooterSubsystemConstants.SPINDEXER_MOTOR.getMotor()
//             );

//             var simState = spindexer.getSimState();
//             simState.Orientation = ChassisReference.CounterClockwise_Positive;
//             simState.setMotorType(ShooterSubsystemConstants.SPINDEXER_MOTOR.getSimType());
//         }

//         spindexerAngularSpeedRPS = spindexer.getVelocity();
//         spindexerAppliedVolts = spindexer.getMotorVoltage();
//         spindexerSupplyCurrentAmps = spindexer.getSupplyCurrent();
//         spindexerStatorCurrentAmps = spindexer.getStatorCurrent();
//         spindexerTemperatureC = spindexer.getDeviceTemp();
//     }

//     @Override
//     public void updateInputs(SpindexerIOInputs inputs) {
//         inputs.spindexerAngularSpeedRadPerSec = Units.rotationsToRadians(spindexerAngularSpeedRPS.getValueAsDouble());
//         inputs.spindexerAppliedVolts = spindexerAppliedVolts.getValueAsDouble();
//         inputs.spindexerSupplyCurrentAmps = spindexerSupplyCurrentAmps.getValueAsDouble();
//         inputs.spindexerStatorCurrentAmps = spindexerStatorCurrentAmps.getValueAsDouble();
//         inputs.spindexerTemperatureC = spindexerTemperatureC.getValueAsDouble();
//     }

//     @Override
//     public void updateSimState() {
//         this.updateSim(LoggedRobot.defaultPeriodSecs, RobotController.getBatteryVoltage());
//     }

//     public void updateSim(double dtSeconds, double supplyVoltage) {
//         // spindexer simulation update
//         var simState = spindexer.getSimState();
//         simState.setSupplyVoltage(supplyVoltage);
//         var motorVoltage = Phoenix6Util.getSimNeutralModeVoltageMeasure(spindexer, simState, spindexerSim);
//         spindexerSim.setInputVoltage(motorVoltage.in(Volts));
//         spindexerSim.update(dtSeconds);
//         simState.setRotorVelocity(
//             Units.radiansToRotations(spindexerSim.getAngularVelocityRadPerSec()) * ShooterSubsystemConstants.SPINDEXER_GEAR_RATIO);
//         simState.setRawRotorPosition(
//             Units.radiansToRotations(spindexerSim.getAngularPositionRad()) * ShooterSubsystemConstants.SPINDEXER_GEAR_RATIO);
//         simState.setRotorAcceleration(
//             Units.radiansToRotations(spindexerSim.getAngularAccelerationRadPerSecSq()) * ShooterSubsystemConstants.SPINDEXER_GEAR_RATIO);
//     }

//     @Override
//     public void setSpindexerTargetSpeedRadPerSec(double speed) {
//         spindexer.setControl(spindexerVelocityRequest.withVelocity(Units.radiansToRotations(speed)));
//     }

//     @Override
//     public void setSpindexerVoltage(double voltage) {
//         spindexer.setControl(Phoenix6Util.voltageControlLimit(spindexerVoltageRequest, voltage));
//     }

//     @Override
//     public void refreshData() {
//         BaseStatusSignal.refreshAll(
//             spindexerAngularSpeedRPS,
//             spindexerAppliedVolts,
//             spindexerSupplyCurrentAmps,
//             spindexerStatorCurrentAmps,
//             spindexerTemperatureC
//         );
//     }
// }
