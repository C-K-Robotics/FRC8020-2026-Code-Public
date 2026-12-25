package org.ckrobotics.robot.subsystems.climb_template;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import lombok.*;

@Getter
@Setter
@NoArgsConstructor
@AllArgsConstructor
public class ClimbSubsystemConfig {
    private ClimbConfig climbConfig = new ClimbConfig();

    @Getter
    @Setter
    @NoArgsConstructor
    @AllArgsConstructor
    public static class ClimbConfig {
        private String canBus = "CANivore";
        private ClimbIOConfig climbIOConfig = new ClimbIOConfig();

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class ClimbIOConfig {
            private MotorConfig climb = new MotorConfig();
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