package org.ckrobotics.robot.subsystems.intake_template;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import lombok.*;

@Getter
@Setter
@NoArgsConstructor
@AllArgsConstructor
public class IntakeSubsystemConfig {
    private IntakeConfig intakeConfig = new IntakeConfig();

    @Getter
    @Setter
    @NoArgsConstructor
    @AllArgsConstructor
    public static class IntakeConfig {
        private String canBus = "CANivore";
        private IntakeIOConfig intakeIOConfig = new IntakeIOConfig();
        private ExtensionIOConfig extensionIOConfig = new ExtensionIOConfig();

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class IntakeIOConfig {
            private int motorID = 51;
            private InvertedValue motorInverted = InvertedValue.CounterClockwise_Positive;
            private NeutralModeValue neutralMode = NeutralModeValue.Coast;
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
        public static class ExtensionIOConfig {
            private int motorID = 52;
            private InvertedValue motorInverted = InvertedValue.CounterClockwise_Positive;
            private NeutralModeValue neutralMode = NeutralModeValue.Brake;
            private double supplyCurrentLimit = 80.0;
            private double statorCurrentLimit = 40.0;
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
