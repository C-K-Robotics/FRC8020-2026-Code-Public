package org.ckrobotics.robot.config;

import static org.unicore.lib.util.MacAddressUtil.getMACAddress;

import org.littletonrobotics.junction.LoggedRobot;
import org.unicore.lib.util.ParamsLoader;

public enum RobotIdentity {
    CYBERTORSK,
    DT_MK4I,
    DT_MK5N,
    DT_MK5N2,
    SIMULATION,
    ;

    // TODO (Winston): Default to our competition robot
    public static final RobotIdentity DEFAULT_IDENTITY = DT_MK5N;

    public static enum Mode {
        /**
         * Running on a real robot.
         */
        REAL,

        /**
         * Running a physics simulator.
         */
        SIM,

        /**
         * Replaying from a log file.
         */
        REPLAY
    }

    public static RobotIdentity getIdentity() {
        if (!LoggedRobot.isReal()) {
            String robotName = System.getenv("ROBOT_NAME");
            System.out.println("ROBOT_NAME: " + robotName);
            if (robotName != null) {
                return RobotIdentity.valueOf(robotName);
            }
        } else {
            String mac = getMACAddress();
            if (!mac.isEmpty()) {
                for (RobotIdentity identity : RobotIdentity.values()) {
                    if (identity == SIMULATION) continue;
                    var config = new ParamsLoader<>(identity.name(), RobotConfig.class).getConfig();
                    if (config.getMacAddresses().contains(mac)) {
                        System.out.println(identity.name() + " MAC Address Matched: " + mac);
                        return identity;
                    }
                }
                System.out.println("No MAC Address Matched: " + mac);
            }
        }

        System.out.println("Defaulting to Robot Identity: " + DEFAULT_IDENTITY.name());
        return DEFAULT_IDENTITY;
    }

    public static Mode getMode() {
        Boolean replayEnable = Boolean.parseBoolean(System.getenv("REPLAY_ENABLE"));
        System.out.println("REPLAY_ENABLE: " + replayEnable);
        return LoggedRobot.isReal() ? Mode.REAL : (replayEnable ? Mode.REPLAY : Mode.SIM);
    }
}
