package org.ckrobotics.robot.subsystems.intake_template;

import org.ironmaple.simulation.IntakeSimulation;
import org.unicore.lib.util.phoenix6.Phoenix6Util.DCMotorTypeWithTalonFX;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.*;
import static edu.wpi.first.units.Units.*;

public class IntakeSubsystemConstants {
    // Sim Notifier Update Interval
    public static final double UPDATE_SIM_INTERVAL_SEC = 0.002; // 500 Hz

    // TODO (Winston): These values are placeholders and should be updated with actual measurements and calculations for the intake subsystem components
    public static final double INTAKE_GEAR_RATIO               = 1.0;
    public static final double INTAKE_J_KG_METERS_SQUARED      = 1.0;
    public static final double EXTENSION_GEAR_RATIO            = 36.0 / 18.0 * 62.0 / 16.0;
    public static final double EXTENSION_J_KG_METERS_SQUARED   = 1.0;

    // Motor models for shooter subsystem components
    public static final DCMotorTypeWithTalonFX INTAKE_MOTOR = DCMotorTypeWithTalonFX.getKrakenX60(1);
    public static final DCMotorTypeWithTalonFX EXTENSION_MOTOR = DCMotorTypeWithTalonFX.getKrakenX60(1);

    // State-Space Models for shooter subsystem components
    public static final LinearSystem<N2, N1, N2> INTAKE_MODEL = LinearSystemId.createDCMotorSystem(
            INTAKE_MOTOR.getMotor(), INTAKE_GEAR_RATIO, INTAKE_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> EXTENSION_MODEL = LinearSystemId.createDCMotorSystem(
            EXTENSION_MOTOR.getMotor(), EXTENSION_GEAR_RATIO, EXTENSION_J_KG_METERS_SQUARED);

    // Additional constants can be defined here as needed
    public static final double FULLY_EXTENDED_EXTENSION_RADIANS = Units.degreesToRadians(15.0);     // There's a backlash of approx. 9.29 degrees in the extension mechanism
    public static final double FULLY_RETRACTED_EXTENSION_RADIANS = Units.degreesToRadians(77.0);
    public static final double HOLD_EXTENSION_RADIANS =  Units.degreesToRadians(60.0);
    public static final double EXTENSION_HOME_RADIANS = FULLY_RETRACTED_EXTENSION_RADIANS;
    public static final double ZEROING_EXTENSION_VOLTAGE = 4.0;   // Voltage to apply to the extension motor during homing/zeroing
    public static final double EXTENSION_ZERO_VELOCITY_THRESHOLD_RADIANS_PER_SECOND = Units.degreesToRadians(0.5);  // Velocity threshold to consider the extension as "zeroed" during homing

    public static final double INTAKE_COLLECT_VOLTAGE           = 5.0;
    public static final double INTAKE_UNCLOG_VOLTAGE            = -6.0;
    public static final double EXTEND_VOLTAGE                   = -2;
    public static final double RETRACT_VOLTAGE_WITHOUT_LOAD     = 2.0;
    // public static final double RETRACT_VOLTAGE_RESIST_HARD_STOP = 1.2;
    public static final double PROCESS_FUEL_TIMEOUT_SEC         = 0.3;
    public static final double PROCESS_FUEL_EXTENSION_VOLTAGE   = 4.0;  // Voltage to apply to the extension motor while processing fuel (tilting the extension)

    public static final double EXTEND_VOLTAGE_THRESHOLD_RADIANS = Units.degreesToRadians(10.0);  // Threshold angle to apply the full extend voltage when extending the extension

    public static final double UNCLOG_OVERRIDE_THRESHOLD_RPM = 100.0;  // Threshold speed (in RPM) to consider the intake as "jammed" and trigger the unclog override

    public static final double getExtendVoltageForAngle(double extensionAngleRadians) {
        return (extensionAngleRadians > FULLY_EXTENDED_EXTENSION_RADIANS + EXTEND_VOLTAGE_THRESHOLD_RADIANS)
                ? EXTEND_VOLTAGE : 0.0;
    }

    public static final InterpolatingDoubleTreeMap EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP = new InterpolatingDoubleTreeMap();
    static {
        // These values are placeholders and should be updated based on the actual gravity compensation requirements of the extension mechanism at different angles
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(FULLY_RETRACTED_EXTENSION_RADIANS, 0.0);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(72.78), 0.3);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(65.48), 0.4);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(61.92), 0.5);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(55.46), 0.6);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(43.94), 0.7);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(Units.degreesToRadians(37.01), 0.8);
        EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.put(FULLY_EXTENDED_EXTENSION_RADIANS, 0.9);
    }

    public static double getGravityCompensatedRetractVoltage(double extensionAngleRadians) {
        return RETRACT_VOLTAGE_WITHOUT_LOAD + EXTENSION_GRAVITY_COMPENSATION_VOLTAGE_MAP.get(extensionAngleRadians);
    }

    public static final Distance INTAKE_WIDTH = Inches.of(23.8);
    public static final Distance INTAKE_EXTENSION_LENGTH = Inches.of(9.6);
    public static final IntakeSimulation.IntakeSide INTAKE_SIDE = IntakeSimulation.IntakeSide.FRONT;
    public static final int MAX_NUM_OF_FUELS_IN_INTAKE = 16;    // TODO: This is a placeholder value and should be updated based on the actual design and capacity
}
