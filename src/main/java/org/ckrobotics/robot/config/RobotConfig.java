package org.ckrobotics.robot.config;

import java.util.List;

import lombok.*;

@Getter
@Setter
@NoArgsConstructor
@AllArgsConstructor
public class RobotConfig {
    private List<String> macAddresses = List.of("");
}

