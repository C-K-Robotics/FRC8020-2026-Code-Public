package org.ckrobotics.robot.subsystems.shooter_template;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import lombok.*;

@Getter
@Setter
@NoArgsConstructor
@AllArgsConstructor
public class ShooterSubsystemConfig {
    private ShooterConfig shooterConfig = new ShooterConfig();

    @Getter
    @Setter
    @NoArgsConstructor
    @AllArgsConstructor
    public static class ShooterConfig {
        private String canBus = "CANivore";
        private ShooterIOConfig shooterIOConfig = new ShooterIOConfig();
        // private SpindexerIOConfig spindexerIOConfig = new SpindexerIOConfig();
        private IndexerIOConfig indexerIOConfig = new IndexerIOConfig();

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class ShooterIOConfig {
            private MotorConfig trigger = new MotorConfig();
            private MotorConfig turret = new MotorConfig();
            private MotorConfig pitch = new MotorConfig();
            private MotorConfig shooterUp = new MotorConfig();
            private MotorConfig shooterDown = new MotorConfig();
        }

        // @Getter
        // @Setter
        // @NoArgsConstructor
        // @AllArgsConstructor
        // public static class SpindexerIOConfig {
        //     private int motorID = 60;
        //     private InvertedValue motorInverted = InvertedValue.CounterClockwise_Positive;
        //     private NeutralModeValue neutralMode = NeutralModeValue.Brake;
        //     private double supplyCurrentLimit = 120.0;
        //     private double statorCurrentLimit = 60.0;
        //     private boolean supplyCurrentLimitEnable = false;
        //     private boolean statorCurrentLimitEnable = false;
        //     private MotorGainsConfig motorGains = new MotorGainsConfig();
        // }

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class IndexerIOConfig {
            private MotorConfig horizontalConvey = new MotorConfig();
            private MotorConfig verticalConvey = new MotorConfig();
        }

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class MotorConfig {
            private int motorID = 60;
            private InvertedValue motorInverted = InvertedValue.CounterClockwise_Positive;
            private NeutralModeValue neutralMode = NeutralModeValue.Brake;
            private double supplyCurrentLimit = 120.0;
            private double statorCurrentLimit = 60.0;
            private boolean supplyCurrentLimitEnable = false;
            private boolean statorCurrentLimitEnable = false;
            private MotorGainsConfig motorGains = new MotorGainsConfig();
        }

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class MotorGainsConfig {
            private double kP = 0.0;
            private double kI = 0.0;
            private double kD = 0.0;
            private double kV = 0.0;
            private double kS = 0.0;
            private double kG = 0.0;
        }
    }
}
