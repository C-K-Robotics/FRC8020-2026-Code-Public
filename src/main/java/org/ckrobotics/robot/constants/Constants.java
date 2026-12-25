package org.ckrobotics.robot.constants;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.units.Units;

import java.util.Map;

public final class Constants {
    public static final class SuperstructureConstants {
        public enum AutomationLevel {
            AUTO_SCORE,
            AUTO_DRIVE_AND_MANUAL_SCORE,
            MANUAL
        }

        public static final double REGULAR_TELEOP_TRANSLATION_COEFFICIENT = 1.0;
        public static final double REGULAR_TELEOP_ROTATION_COEFFICIENT = 0.7;
        public static final double REDUCED_LEVEL_ONE_TELEOP_TRANSLATION_COEFFICIENT = 0.5;
        public static final double REDUCED_LEVEL_ONE_TELEOP_ROTATION_COEFFICIENT = 0.5;
        public static final double REDUCED_LEVEL_TWO_TELEOP_TRANSLATION_COEFFICIENT = 0.3;
        public static final double REDUCED_LEVEL_TWO_TELEOP_ROTATION_COEFFICIENT = 0.3;

        public static final double DRIVE_TO_POINT_SCORE_TELEOP_ROTATION_TOLERANCE_DEGREES = 2.0;

        public static final class ForceRelocalizeLocations {
            public static final Pose2d BLUE_LEFT_CORNER = new Pose2d(0.4635, 7.67, Rotation2d.kZero);
            public static final Pose2d BLUE_RIGHT_CORNER = new Pose2d(0.4635, 0.4, Rotation2d.kZero);
            public static final Pose2d RED_LEFT_CORNER = new Pose2d(16.077, 0.4, Rotation2d.kPi);
            public static final Pose2d RED_RIGHT_CORNER = new Pose2d(16.077, 7.67, Rotation2d.kPi);

            public static final Pose2d getAllianceLeftCornerPose() {
                return FieldConstants.isBlueAlliance() ? BLUE_LEFT_CORNER : RED_LEFT_CORNER;
            }

            public static final Pose2d getAllianceRightCornerPose() {
                return FieldConstants.isBlueAlliance() ? BLUE_RIGHT_CORNER : RED_RIGHT_CORNER;
            }
        }
    }

    public static final class HubConstants {
        public enum HubFaces {
            NEAR,
            FAR,
            LEFT,
            RIGHT
        }

        public static final Map<Pose2d, Integer> blueAlliancePoseToTagIDsMap = Map.of(
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_RIGHT_CENTER).toPose2d(), FieldConstants.BLUE_HUB_RIGHT_CENTER,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_FAR_OFFSET).toPose2d(), FieldConstants.BLUE_HUB_FAR_OFFSET,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_FAR_CENTER).toPose2d(), FieldConstants.BLUE_HUB_FAR_CENTER,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_LEFT_CENTER).toPose2d(), FieldConstants.BLUE_HUB_LEFT_CENTER,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_LEFT_OFFSET).toPose2d(), FieldConstants.BLUE_HUB_LEFT_OFFSET,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_NEAR_OFFSET).toPose2d(), FieldConstants.BLUE_HUB_NEAR_OFFSET,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_NEAR_CENTER).toPose2d(), FieldConstants.BLUE_HUB_NEAR_CENTER,
                FieldConstants.getTagPose(FieldConstants.BLUE_HUB_RIGHT_OFFSET).toPose2d(), FieldConstants.BLUE_HUB_RIGHT_OFFSET);

        public static final Map<Pose2d, Integer> redAlliancePoseToTagIDsMap = Map.of(
                FieldConstants.getTagPose(FieldConstants.RED_HUB_RIGHT_CENTER).toPose2d(), FieldConstants.RED_HUB_RIGHT_CENTER,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_FAR_OFFSET).toPose2d(), FieldConstants.RED_HUB_FAR_OFFSET,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_FAR_CENTER).toPose2d(), FieldConstants.RED_HUB_FAR_CENTER,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_LEFT_CENTER).toPose2d(), FieldConstants.RED_HUB_LEFT_CENTER,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_LEFT_OFFSET).toPose2d(), FieldConstants.RED_HUB_LEFT_OFFSET,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_NEAR_OFFSET).toPose2d(), FieldConstants.RED_HUB_NEAR_OFFSET,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_NEAR_CENTER).toPose2d(), FieldConstants.RED_HUB_NEAR_CENTER,
                FieldConstants.getTagPose(FieldConstants.RED_HUB_RIGHT_OFFSET).toPose2d(), FieldConstants.RED_HUB_RIGHT_OFFSET);
    }


    public static final boolean SILENCE_JOYSTICK_WARNINGS_IN_SIMULATOR = true;
    public static final String operatorDashboardName = "Dashboard";
    public static final String autoChooserName = "SmartDashboard/Auto/Programs";
}
