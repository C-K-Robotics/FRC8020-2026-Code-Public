package org.ckrobotics.robot.subsystems.shooter_template;

import org.ckrobotics.robot.constants.FieldConstants;
import org.unicore.lib.util.phoenix6.Phoenix6Util.DCMotorTypeWithTalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;

public class ShooterSubsystemConstants {
    // Sim Notifier Update Interval
    public static final double UPDATE_SIM_INTERVAL_SEC = 0.002; // 500 Hz
    public static final boolean USE_SETPOINTS_FOR_FUEL_SIM = true;  // Whether to use the shooter setpoint logic to determine shooter velocity for fuel simulation.

    // Gear ratios and moments of inertia for shooter subsystem components
    public static final double SPINDEXER_GEAR_RATIO           = (42.0 / 15.0) * (58.0 / 12.0); // 42T Spindexer to 15T Intermediate to 58T Spur to 12T Pinion
    public static final double SPINDEXER_J_KG_METERS_SQUARED   = 0.5;                           // TODO: Update with actual value
    public static final double HORIZONTAL_CONVEY_GEAR_RATIO               = (3.0 / 1.0);                           // TODO: Update with actual gear ratio
    public static final double HORIZONTAL_CONVEY_J_KG_METERS_SQUARED      = 1.0;                              // TODO: Update with actual value
    public static final double VERTICAL_CONVEY_GEAR_RATIO               = (18.0 / 18.0);                           // TODO: Update with actual gear ratio
    public static final double VERTICAL_CONVEY_J_KG_METERS_SQUARED      = 1.0;                              // TODO: Update with actual value
    public static final double TRIGGER_GEAR_RATIO              = (36.0 / 18.0);                           // Direct Drive
    public static final double TRIGGER_J_KG_METERS_SQUARED     = 0.002;
    public static final double TURRET_GEAR_RATIO               = (80.0 / 18.0) * (9.0 / 1.0) ;   // 80T Turret to 18T Intermediate to 9:1 Planetary
    public static final double TURRET_J_KG_METERS_SQUARED      = 170.0;                         // TODO: Update this value with actual MOI for the turret mechanism
    public static final double PITCH_GEAR_RATIO                = 180.0 / 10.0;                  // 180T Racket Pinion to 10T Spur
    public static final double PITCH_J_KG_METERS_SQUARED       = 120.0;                         // TODO: Update this value with actual MOI for the pitch mechanism
    public static final double PITCH_EFFECTIVE_ARM_LENGTH_METERS = 17.0;                        // TODO: Update this value with actual effective arm length for the pitch mechanism
    public static final double SHOOTER_GEAR_RATIO              = 1.0;                           // Direct Drive
    public static final double SHOOTER_J_KG_METERS_SQUARED     = 1.05;                          // TODO: Update this value with actual MOI for the flywheel

    // Motor models for shooter subsystem components
    public static final DCMotorTypeWithTalonFX SPINDEXER_MOTOR = DCMotorTypeWithTalonFX.getKrakenX44(1);
    public static final DCMotorTypeWithTalonFX HORIZONTAL_CONVEY_MOTOR = DCMotorTypeWithTalonFX.getKrakenX44(1);
    public static final DCMotorTypeWithTalonFX VERTICAL_CONVEY_MOTOR = DCMotorTypeWithTalonFX.getKrakenX60(1);
    public static final DCMotorTypeWithTalonFX TRIGGER_MOTOR = DCMotorTypeWithTalonFX.getKrakenX44(1);
    public static final DCMotorTypeWithTalonFX TURRET_MOTOR = DCMotorTypeWithTalonFX.getKrakenX44(1);
    public static final DCMotorTypeWithTalonFX PITCH_MOTOR = DCMotorTypeWithTalonFX.getKrakenX44(1);
    public static final DCMotorTypeWithTalonFX SHOOTER_MOTOR = DCMotorTypeWithTalonFX.getKrakenX60(1);

    // State-Space Models for shooter subsystem components
    public static final LinearSystem<N2, N1, N2> SPINDEXER_MODEL = LinearSystemId.createDCMotorSystem(
            SPINDEXER_MOTOR.getMotor(), SPINDEXER_GEAR_RATIO, SPINDEXER_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> HORIZONTAL_CONVEY_MODEL = LinearSystemId.createDCMotorSystem(
            HORIZONTAL_CONVEY_MOTOR.getMotor(), HORIZONTAL_CONVEY_GEAR_RATIO, HORIZONTAL_CONVEY_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> VERTICAL_CONVEY_MODEL = LinearSystemId.createDCMotorSystem(
            VERTICAL_CONVEY_MOTOR.getMotor(), VERTICAL_CONVEY_GEAR_RATIO, VERTICAL_CONVEY_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> TRIGGER_MODEL = LinearSystemId.createDCMotorSystem(
            TRIGGER_MOTOR.getMotor(), TRIGGER_GEAR_RATIO, TRIGGER_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> TURRET_MODEL = LinearSystemId.createDCMotorSystem(
            TURRET_MOTOR.getMotor(), TURRET_GEAR_RATIO, TURRET_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> PITCH_MODEL = LinearSystemId.createDCMotorSystem(
            PITCH_MOTOR.getMotor(), PITCH_GEAR_RATIO, PITCH_J_KG_METERS_SQUARED);
    public static final LinearSystem<N2, N1, N2> SHOOTER_MODEL = LinearSystemId.createDCMotorSystem(
            SHOOTER_MOTOR.getMotor(), SHOOTER_GEAR_RATIO, SHOOTER_J_KG_METERS_SQUARED);

    // Additional constants can be defined here as needed
    public static final double MAX_PITCH_ELEVATION_RADIANS = Units.degreesToRadians(74.4);
    public static final double MIN_PITCH_ELEVATION_RADIANS = Units.degreesToRadians(46.4);

    public static final double PASSING_TOLERANCE = 0.5; // Meters, tolerance for determining if robot is in position to pass fuel to alliance zone
    public static final double PASSING_SAFETY_DISTANCE_FROM_NET = 0.3; // Meters, minimum distance from fuel to the net for passing, to avoid collisions with the net.

    // TODO (albert): Consider setting tolerance based on distance to target
    public static final Translation2d BLUE_LEFT_PASSING_SETPOINT = new Translation2d(3.6, 6.0); // TODO (albert): Update with actual values
    public static final Translation2d BLUE_RIGHT_PASSING_SETPOINT = new Translation2d(3.6, 2.0); // TODO (albert): Update with actual values
    public static final Translation2d RED_LEFT_PASSING_SETPOINT = new Translation2d(13.0, 2.0); // TODO (albert): Update with actual values
    public static final Translation2d RED_RIGHT_PASSING_SETPOINT = new Translation2d(13.0, 6.0); // TODO (albert): Update with actual values

    public static final Translation2d BLUE_NET_FAR_LEFT_CORNER = FieldConstants.Hub.BLUE_FAR_LEFT_CORNER.plus(new Translation2d(0.2606, 0.1452));
    public static final Translation2d BLUE_NET_FAR_RIGHT_CORNER = FieldConstants.Hub.BLUE_FAR_RIGHT_CORNER.plus(new Translation2d(0.2606, -0.1452));
    public static final Translation2d RED_NET_FAR_LEFT_CORNER = FieldConstants.Hub.RED_FAR_LEFT_CORNER.plus(new Translation2d(-0.2606, -0.1452));
    public static final Translation2d RED_NET_FAR_RIGHT_CORNER = FieldConstants.Hub.RED_FAR_RIGHT_CORNER.plus(new Translation2d(-0.2606, 0.1452));


    // Temporarily place holder values
    public static class AimingTolerances {
        public static final double TURRET_AIMING_TOLERANCE_METERS = 0.25; // Meters
        public static final double TURRET_AIMING_THRESHOLD_RADIANS_PER_SECOND = 2.0; // placeholder value
        public static final double TURRET_PASSING_TOLERANCE_RADIANS = Units.degreesToRadians(5.0); // Radians
        public static final double TURRET_PASSING_TOLERANCE_METERS = 0.5; // Meters
        public static final double PITCH_ELEVATION_TOLERANCE_RADIANS = Units.degreesToRadians(5.0); // Radians
        public static final double SHOOTER_SPEED_TOLERANCE_RPM = 500.0; // RPM
    }

    // Zero/Home Configuration
    public static final double TURRET_HOME_RADIANS = 0.0;  // Facing forward
    public static final double PITCH_ELEVATION_HOME_RADIANS = MAX_PITCH_ELEVATION_RADIANS;
    public static final Pose3d SHOOTER_BASE_HOME_POSE = new Pose3d(-0.1524, 0.0889, 0.35855,                // TODO: Data from Jason Yang, needs to confirm with CAD model
                                                                    new Rotation3d(0.0, 0.0, TURRET_HOME_RADIANS));
    public static final Transform3d SHOOTER_BASE_TO_HOOD_TRANSFORM = new Transform3d(new Translation3d(0.1, 0.0, 0.0608),
                                                                                     new Rotation3d(0.0, Math.PI/2 - PITCH_ELEVATION_HOME_RADIANS, TURRET_HOME_RADIANS));
    public static final Pose3d SHOOTER_HOOD_HOME_POSE = SHOOTER_BASE_HOME_POSE.plus(SHOOTER_BASE_TO_HOOD_TRANSFORM);
    public static final double SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS = 0.1;

    public static final double MAX_SHOOTER_RPM = 5000.0;
    public static final double MIN_SHOOTER_RPM = 0.0;

    public static final double MAX_TURRET_ROTATION_RADIANS = Units.degreesToRadians(210.0);
    public static final double MIN_TURRET_ROTATION_RADIANS = Units.degreesToRadians(-210.0);

    // Control Loop Constants
    public static final double TRIGGER_VOLTAGE = 8.0;          // Voltage applied to trigger motor when active
    public static final double SPINDEXER_AIMING_VOLTAGE = 7.0;         // Voltage applied to spindexer motor when active
    public static final double SPINDEXER_PASSING_VOLTAGE = 9.0;
    public static final double HORIZONTAL_CONVEY_AIMING_VOLTAGE = 4.0;         // TODO(albert) : To be tuned
    public static final double HORIZONTAL_CONVEY_PASSING_VOLTAGE = 4.0;        // TODO(albert) : To be tuned
    public static final double HORIZONTAL_CONVEY_REJECT_VOLTAGE = -6.0;        // TODO(albert) : To be tuned
    public static final double VERTICAL_CONVEY_AIMING_VOLTAGE = 3.0;         // TODO(albert) : To be tuned
    public static final double VERTICAL_CONVEY_PASSING_VOLTAGE = 3.0;        // TODO(albert) : To be tuned
    public static final double VERTICAL_CONVEY_REJECT_VOLTAGE = -3.0;        // TODO(albert) : To be tuned
    public static final double TRIGGER_REJECT_VOLTAGE = -4.0;
    public static final double SPINDEXER_REJECT_VOLTAGE = -4.4;
    public static final double SHOOTER_REJECT_VOLTAGE = -7.0;
    public static final double TURRET_TESTING_ROT_RIGHT_VOLTAGE = -0.5;
    public static final double TURRET_TESTING_ROT_LEFT_VOLTAGE = 0.5;

    public static final double SPINUP_WAIT_TIME_SECONDS = 0.5; // Time to wait for shooter to spin up before feeding fuel
    public static final double TRIGGER_JAMMED_THRESHOLD_RPM = 250.0; // Threshold speed (in RPM) to consider the trigger as "jammed" and stop feeding fuel
    public static final int JAM_DETECTION_THRESHOLD_LOOPS = 20;
    public static final int UNJAM_DURATION_LOOPS = 20;

    // Shooter Velocity Mapping
    // with velocity correction for improved accuracy (but never validated) 
    // 15 mm
    public static final double[] SHOOTER_RPS_MAP_COEFFS = {-4.732919698023435, 0.5072015010796642, -0.0038353669899152693, -0.003880428238500544, 4.8168637504952816e-05, -0.00021743323149131522};
    public static final double[] SHOOTER_VEL_MAP_COEFFS = {43.28946013958957, -3.6358940107956754, -0.4087635207571755, 0.40395090321042726, 0.029677661156294444, 0.0023076527386916013};
    // 23 mm
    // public static final double[] SHOOTER_RPS_MAP_COEFFS = {-18.18827315501615, 1.1950782030202065, 0.03494076968968976, -0.006155575843715788, -0.0076228402115160465, 0.0015714688704724367};
    // public static final double[] SHOOTER_VEL_MAP_COEFFS = {117.88264762537746, -16.80408837467264, -1.1535234745207532, 0.3902440772485973, 0.23071811009041765, -0.003988193609014701};
    // 27 mm
    // public static final double[] SHOOTER_RPS_MAP_COEFFS = {-20.09622110538368, 1.16025181793504, 0.11409938343873151, -0.00584887354193897, -0.007515000611493461, 0.000952879784930527};
    // public static final double[] SHOOTER_VEL_MAP_COEFFS = {134.60033342124987, -18.077360822563257, -1.5219996217511496, 0.4647383013260909, 0.2323245981835549, -0.0012323306092092423};

    // without velocity correction
    // 15 mm
    // public static final double[] SHOOTER_RPS_MAP_COEFFS = {-7.028822629760275, 0.525105905364503, 0.05625017253279435, -0.004001757695284047, -0.00018640616397125331, -0.0005991835633910592};
    // public static final double[] SHOOTER_VEL_MAP_COEFFS = {53.94975588609614, -4.340492624033922, -0.6707447546339748, 0.43157976284607347, 0.03766069725936916, 0.0038587358319990273};
    // 23 mm
    // public static final double[] SHOOTER_RPS_MAP_COEFFS = {-12.852831505799672, 1.071633967078287, -0.053319643772270026, -0.005501254068649708, -0.0065412204554679, 0.0018940447391689874};
    // public static final double[] SHOOTER_VEL_MAP_COEFFS = {117.4458511392489, -17.41838336509051, -1.088532077644269, 0.46196456887540294, 0.22180627573770062, -0.003628128996844282};
    // 27 mm
    // public static final double[] SHOOTER_RPS_MAP_COEFFS = {-20.23818082654492, 1.1609302393010583, 0.11904387284782203, -0.0061511146532293726, -0.00712682970026135, 0.0007690739610815012};
    // public static final double[] SHOOTER_VEL_MAP_COEFFS = {145.96998541372034, -19.348169725886, -1.7393843420282742, 0.5463756733534795, 0.23067785915404926, 0.000832245548373578};

    // Passing Voltage Mapping
    public static final InterpolatingDoubleTreeMap PASSING_VOLTAGE_MAP = new InterpolatingDoubleTreeMap();
    static {
        PASSING_VOLTAGE_MAP.put(1.666, 3.0);
        PASSING_VOLTAGE_MAP.put(2.428, 3.5);
        PASSING_VOLTAGE_MAP.put(3.250, 4.0);
        PASSING_VOLTAGE_MAP.put(4.160, 4.4);
        PASSING_VOLTAGE_MAP.put(5.225, 4.8);
        PASSING_VOLTAGE_MAP.put(6.324, 5.8);
        PASSING_VOLTAGE_MAP.put(7.434, 6.2);
        PASSING_VOLTAGE_MAP.put(8.798, 6.8);
        PASSING_VOLTAGE_MAP.put(9.895, 7.3);
    }

    public static double getPassingVoltage(double robotPoseXMeters) {
        return PASSING_VOLTAGE_MAP.get(
            Math.abs(FieldConstants.Hub.getNearFace().getX() - robotPoseXMeters)
        );
    }

    // Shooter Velocity and Angle Pairs at fixed locations
    public record ShooterSetpoint(double shooterRPM, double pitchDegrees) {}
    public static final ShooterSetpoint SHOOTER_SETPOINT_AT_TRENCH = new ShooterSetpoint(2600.0, 74.0);
    public static final ShooterSetpoint SHOOTER_SETPOINT_AT_HUB_FRONT = new ShooterSetpoint(1800.0, 74.0);
    public static final ShooterSetpoint SHOOTER_SETPOINT_AT_DEPOT = new ShooterSetpoint(2800.0, 74.0);      // TODO: Find fixed-point shooter setpoint
    public static final ShooterSetpoint SHOOTER_SETPOINT_AT_OUTPOST = new ShooterSetpoint(2323.69, 46.85);    // TODO: Find fixed-point shooter setpoint
    public static final ShooterSetpoint SHOOTER_SETPOINT_AT_TOWER = new ShooterSetpoint(2500.0, 74.0);      // TODO: Find fixed-point shooter setpoint

    // AIMING SHOOTER SETPOINTS SOLVED WITH MA57
    // Optimized for all kinds of durometer
    public static final double[] AIMING_SHOOTER_VELOCITY_RPM_COEFFS = {1944.3507561386207, -38.86850536497795, -8.826898139086428, 24.429600325153665, -3.7744704554679913, -12.53476598270914, -0.5786321480283512, -3.9907460604973486, 7.352280914389537, -3.550995691249986};
    public static final double[] AIMING_SHOOTER_ANGLE_DEG_COEFFS = {109.93359002838508, -25.860473014787484, 17.78016731382685, 3.473190558637665, -4.176830338553397, 1.4577346170805814, -0.1636451354532653, 0.21706743257270394, -0.11984971259275135, 0.046654610298149546};

    // PASSING SHOOTER SETPOINTS SOLVED WITH MA57
    public static final double[] PASSING_SHOOTER_VELOCITY_RPM_COEFFS = {1536.2838109543209, -150.48722659665083, 154.54517178468615, 88.02881966914465, -152.32160091609316, 64.85028497457223, -5.610023313961698, 7.802603776044604, 4.822555292740547, -8.987155848646264};
    public static final double[] PASSING_SHOOTER_ANGLE_DEG_COEFFS = {89.99471618550389, -18.712127426955597, 16.761320986880754, 4.263407698666117, -7.813822603458743, 3.3287339173387727, -0.3049533243382548, 0.8683786271422584, -0.7506047716431423, 0.19866727106353768};


    public static double getShootVelocityFromRPM(double rpm, double angleRadians) {
        double rps = rpm / 60.0; // Convert RPM to RPS
        double angleDegrees = Units.radiansToDegrees(angleRadians);
        double[] c = SHOOTER_RPS_MAP_COEFFS;
        return c[0] + c[1] * rps + c[2] * angleDegrees + c[3] * rps * rps + c[4] * rps * angleDegrees + c[5] * angleDegrees * angleDegrees;
    }

    // TODO: WARNING, this is mapping is inaccurate since the inverse of a quadratic is not a quadratic.
    public static double getRPMFromShootVelocity(double velocityMetersPerSecond, double angleRadians) {
        double[] c = SHOOTER_VEL_MAP_COEFFS;
        double angleDegrees = Units.radiansToDegrees(angleRadians);
        double rps = c[0] + c[1] * velocityMetersPerSecond + c[2] * angleDegrees + c[3] * velocityMetersPerSecond * velocityMetersPerSecond + c[4] * velocityMetersPerSecond * angleDegrees + c[5] * angleDegrees * angleDegrees;
        return rps * 60.0; // Convert RPS back to RPM
    }

    // TODO: Please do not use this, as it is a hack to compensate for the fact that the shooter velocity mapping is not perfectly accurate, and it may cause more issues than it solves. It is better to improve the shooter velocity mapping with more data and better fitting than to use this compensation.
    // private static final double[] SHOOTER_RPM_COMPENSATION_COEFFS = {119.13986036118607, -199.4808772177485, 95.3219445968708, -9.662634818593517};
    // private static double calculateShooterRPMCompensation(double targetRelativeShooterBaseDistanceMeters) {
    //     double[] c = SHOOTER_RPM_COMPENSATION_COEFFS;
    //     return c[0] + c[1] * targetRelativeShooterBaseDistanceMeters + c[2] * targetRelativeShooterBaseDistanceMeters * targetRelativeShooterBaseDistanceMeters + c[3] * targetRelativeShooterBaseDistanceMeters*targetRelativeShooterBaseDistanceMeters*targetRelativeShooterBaseDistanceMeters;
    // }

    public static double calculateOptimalShooterRPM(double targetRelativeShooterBaseDistanceMeters, double targetRelativeShooterBaseRadialVelocityMetersPerSecond, double[] SHOOTER_VELOCITY_RPM_COEFFS) {
        return MathUtil.clamp(
            sampleFrom3DPolynomialSurface(targetRelativeShooterBaseDistanceMeters, targetRelativeShooterBaseRadialVelocityMetersPerSecond, SHOOTER_VELOCITY_RPM_COEFFS), // + calculateShooterRPMCompensation(targetRelativeShooterBaseDistanceMeters),
            MIN_SHOOTER_RPM,
            MAX_SHOOTER_RPM
        );
    }

    public static double calculateOptimalPitchAngleDegrees(double targetRelativeShooterBaseDistanceMeters, double targetRelativeShooterBaseRadialVelocityMetersPerSecond, double[] SHOOTER_ANGLE_DEG_COEFFS) {
        return MathUtil.clamp(
            sampleFrom3DPolynomialSurface(targetRelativeShooterBaseDistanceMeters, targetRelativeShooterBaseRadialVelocityMetersPerSecond, SHOOTER_ANGLE_DEG_COEFFS),
            Units.radiansToDegrees(MIN_PITCH_ELEVATION_RADIANS),
            Units.radiansToDegrees(MAX_PITCH_ELEVATION_RADIANS)
        );
    }

    private static double sampleFrom3DPolynomialSurface(double x, double y, double[] c) {
        return c[0]
                + y * (c[2] + y * (c[5] + y * c[9]))
                + x * (c[1] + y * (c[4] + y * c[8])
                            + x * (c[3] + y * c[7] + x * c[6]));
    }

    public static Translation3d calculateShootOnTheMoveShotVector(double shooterRPM, double pitchElevationRadians, double tangentialVelocityMetersPerSecond) {
        // Stationary (or with radial velocity only) shooting vector in the shooter frame of reference
        // And then subtract the tangential velocity to get the actual shot vector needed to hit the target when shooting on the move
        double shootVelocityMetersPerSecond = getShootVelocityFromRPM(shooterRPM, pitchElevationRadians);
        return new Translation3d(
                shootVelocityMetersPerSecond * Math.cos(pitchElevationRadians) - 0.0,
                0.0 - tangentialVelocityMetersPerSecond,
                shootVelocityMetersPerSecond * Math.sin(pitchElevationRadians) - 0.0);
    }

    public record ShotVectorComponents(double rpm, double pitchElevationRadians, double turretAngleRadians) {}
    public static ShotVectorComponents calculateShotVectorComponentsFromShotVector(Translation3d shotVector, double originalTurretTargetAngleRadians) {
        double pitchTargetElevationAngleRadians = Math.PI/2 - Math.acos(shotVector.getZ() / shotVector.getNorm());
        return new ShotVectorComponents(
                getRPMFromShootVelocity(shotVector.getNorm(), pitchTargetElevationAngleRadians),
                pitchTargetElevationAngleRadians,
                originalTurretTargetAngleRadians + Math.atan2(shotVector.getY(), shotVector.getX()));
    }

    public record TurretSetpoint(double angleRad, double speedRadiansPerSecond) {}
    public static TurretSetpoint calculateAdjustedTargetBasedOnSoftLimits(double targetAngleRad, double targetSpeedRadiansPerSecond, double currentAngleRad) {
        // Find the shortest path 
        double error = MathUtil.angleModulus(targetAngleRad - currentAngleRad);
        double adjustedTarget = currentAngleRad + error;

        // Only wrap if we exceed the "soft" limits
        if (adjustedTarget > MAX_TURRET_ROTATION_RADIANS) {
            adjustedTarget -= Math.PI * 2;
        } else if (adjustedTarget < MIN_TURRET_ROTATION_RADIANS) {
            adjustedTarget += Math.PI * 2;
        }

        return new TurretSetpoint(adjustedTarget, targetSpeedRadiansPerSecond);
    }

    public static double getYFromLineCoefficients(double x, double[] lineCoeffs) {
        return lineCoeffs[0] + lineCoeffs[1] * x;
    }

    private static double[] getLineCoefficients(Translation2d point1, Translation2d point2) {
        double x1 = point1.getX();
        double y1 = point1.getY();
        double x2 = point2.getX();
        double y2 = point2.getY();

        if (Math.abs(x2 - x1) < 1e-9) {
            throw new IllegalArgumentException("Cannot compute line coefficients for vertical line (x1 == x2)");
        }
        double b = (y2 - y1) / (x2 - x1);
        double a = y1 - b * x1;
        return new double[]{a, b};
    }

    public static double[] getLeftPassingLineCoefficients() {
        if (FieldConstants.isBlueAlliance()) {
            return getLineCoefficients(BLUE_LEFT_PASSING_SETPOINT, BLUE_NET_FAR_LEFT_CORNER.plus(new Translation2d(0.0, PASSING_SAFETY_DISTANCE_FROM_NET)));
        } else {
            return getLineCoefficients(RED_LEFT_PASSING_SETPOINT, RED_NET_FAR_LEFT_CORNER.plus(new Translation2d(0.0, -PASSING_SAFETY_DISTANCE_FROM_NET)));
        }
    }

    public static double[] getRightPassingLineCoefficients() {
        if (FieldConstants.isBlueAlliance()) {
            return getLineCoefficients(BLUE_RIGHT_PASSING_SETPOINT, BLUE_NET_FAR_RIGHT_CORNER.plus(new Translation2d(0.0, -PASSING_SAFETY_DISTANCE_FROM_NET)));
        } else {
            return getLineCoefficients(RED_RIGHT_PASSING_SETPOINT, RED_NET_FAR_RIGHT_CORNER.plus(new Translation2d(0.0, PASSING_SAFETY_DISTANCE_FROM_NET)));
        }
    }
}
