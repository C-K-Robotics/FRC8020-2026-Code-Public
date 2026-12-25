package org.ckrobotics.robot.subsystems.climb_template;

import org.unicore.lib.util.phoenix6.Phoenix6Util.DCMotorTypeWithTalonFX;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.LinearSystemId;

public class ClimbSubsystemConstants {
    // Sim Notifier Update Interval
    public static final double UPDATE_SIM_INTERVAL_SEC = 0.002; // 500 Hz

    public static final double CLIMB_GEAR_RATIO = (5.0 / 1.0) * (9.0 / 1.0); // 5:1 Planetary to 9:1 Planetary (Missing sprocket ratio)
    public static final double CLIMB_J_KG_METERS_SQUARED = 0.0000543;

    public static final double DRUM_RADIUS_METERS = 0.02268;
    public static final double DRUM_CIRCUMFERENCE = 2.0 * Math.PI * DRUM_RADIUS_METERS;
    public static final double MAX_CLIMB_HEIGHT_METERS = 0.30;
    public static final double HOLD_CLIMB_HEIGHT_METERS = 0.15;
    public static final double MIN_CLIMB_HEIGHT_METERS = 0.0;
    public static final double LOADING_MASS_KG = 52.0;
    public static final double CLIMB_EXTEND_VOLTAGE = 5.0;
    public static final double CLIMB_RETRACT_VOLTAGE = -5.0;

    // Motor models for shooter subsystem components
    public static final DCMotorTypeWithTalonFX CLIMB_MOTOR = DCMotorTypeWithTalonFX.getKrakenX60(1);

    // State-Space Models for shooter subsystem components
    public static final LinearSystem<N2, N1, N2> CLIMB_MODEL = LinearSystemId.createDCMotorSystem(
            CLIMB_MOTOR.getMotor(), CLIMB_GEAR_RATIO, CLIMB_J_KG_METERS_SQUARED);

    // Additional constants can be defined here as needed
}
