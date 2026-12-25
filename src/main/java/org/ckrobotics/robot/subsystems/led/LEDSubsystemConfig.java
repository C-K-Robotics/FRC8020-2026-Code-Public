package org.ckrobotics.robot.subsystems.led;

import lombok.*;

@Getter
@Setter
@NoArgsConstructor
@AllArgsConstructor
public class LEDSubsystemConfig {
    private LEDConfig ledConfig = new LEDConfig();

    @Getter
    @Setter
    @NoArgsConstructor
    @AllArgsConstructor
    public static class LEDConfig {
        private LEDIOConfig ledIOConfig = new LEDIOConfig();

        @Getter
        @Setter
        @NoArgsConstructor
        @AllArgsConstructor
        public static class LEDIOConfig {
            private int candleID = 1;
            private String canBus = "canivore";
        }
    }
}
