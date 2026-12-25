package org.ckrobotics.robot.constants;

import org.unicore.lib.util.field.FieldInfo26;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;

@SuppressWarnings("UnusedVariable")
public class FieldConstants extends FieldInfo26 {
    public static final Pose2d FAR_LEFT_STARTING_POSE_BLUE = new Pose2d(7.2, 7, Rotation2d.k180deg);
    public static final Pose2d FAR_LEFT_STARTING_POSE_RED = new Pose2d(
            FIELD_LENGTH - FAR_LEFT_STARTING_POSE_BLUE.getX(),
            FIELD_WIDTH - FAR_LEFT_STARTING_POSE_BLUE.getY(),
            Rotation2d.kZero);
    public static final Pose2d FAR_RIGHT_STARTING_POSE_BLUE = new Pose2d(
            FAR_LEFT_STARTING_POSE_BLUE.getX(), FIELD_WIDTH - FAR_LEFT_STARTING_POSE_BLUE.getY(), Rotation2d.k180deg);
    public static final Pose2d FAR_RIGHT_STARTING_POSE_RED = new Pose2d(
            FIELD_LENGTH - FAR_RIGHT_STARTING_POSE_BLUE.getX(),
            FIELD_WIDTH - FAR_RIGHT_STARTING_POSE_BLUE.getY(),
            Rotation2d.kZero);

    public static final Pose2d LEFT_STARTING_POSE_BLUE = new Pose2d(7.2, 6.14, Rotation2d.fromDegrees(45.0));
    public static final Pose2d LEFT_STARTING_POSE_RED = new Pose2d(
            FIELD_LENGTH - LEFT_STARTING_POSE_BLUE.getX(),
            FIELD_WIDTH - LEFT_STARTING_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(-135.0)); // todo red angles are wrong
    public static final Pose2d RIGHT_STARTING_POSE_BLUE = new Pose2d(
            LEFT_STARTING_POSE_BLUE.getX(),
            FIELD_WIDTH - LEFT_STARTING_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(-45.0));
    public static final Pose2d RIGHT_STARTING_POSE_RED = new Pose2d(
            FIELD_LENGTH - RIGHT_STARTING_POSE_BLUE.getX(),
            FIELD_WIDTH - RIGHT_STARTING_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(135.0)); // todo red angles are wrong

    public static final Pose2d LEFT_STATION_PICKUP_POSE_BLUE = new Pose2d(0.6, 7.85, Rotation2d.fromDegrees(135));

    public static final Pose2d LEFT_STATION_PICKUP_POSE_RED = new Pose2d(
            FIELD_LENGTH - LEFT_STATION_PICKUP_POSE_BLUE.getX(),
            FIELD_WIDTH - LEFT_STATION_PICKUP_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(-55));
    public static final Pose2d RIGHT_STATION_PICKUP_POSE_BLUE = new Pose2d(
            LEFT_STATION_PICKUP_POSE_BLUE.getX(),
            FIELD_WIDTH - LEFT_STATION_PICKUP_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(-135));
    public static final Pose2d RIGHT_STATION_PICKUP_POSE_RED = new Pose2d(
            FIELD_LENGTH - RIGHT_STATION_PICKUP_POSE_BLUE.getX(),
            FIELD_WIDTH - RIGHT_STATION_PICKUP_POSE_BLUE.getY(),
            Rotation2d.fromDegrees(55));

    public static Pose2d getFarLeftStartingPose(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? FAR_LEFT_STARTING_POSE_BLUE : FAR_LEFT_STARTING_POSE_RED;
    }

    public static Pose2d getFarRightStartingPose(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? FAR_RIGHT_STARTING_POSE_BLUE : FAR_RIGHT_STARTING_POSE_RED;
    }

    public static Pose2d getLeftStartingPose(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? LEFT_STARTING_POSE_BLUE : LEFT_STARTING_POSE_RED;
    }

    public static Pose2d getRightStartingPose(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? RIGHT_STARTING_POSE_BLUE : RIGHT_STARTING_POSE_RED;
    }

    public static Pose2d getLeftStationPickup(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? LEFT_STATION_PICKUP_POSE_BLUE : LEFT_STATION_PICKUP_POSE_RED;
    }

    public static Pose2d getRightStationPickup(DriverStation.Alliance alliance) {
        return alliance == DriverStation.Alliance.Blue ? RIGHT_STATION_PICKUP_POSE_BLUE : RIGHT_STATION_PICKUP_POSE_RED;
    }

    public static Pose2d getFarLeftStartingPose() {
        return isBlueAlliance() ? FAR_LEFT_STARTING_POSE_BLUE : FAR_LEFT_STARTING_POSE_RED;
    }

    public static Pose2d getFarRightStartingPose() {
        return isBlueAlliance() ? FAR_RIGHT_STARTING_POSE_BLUE : FAR_RIGHT_STARTING_POSE_RED;
    }

    public static Pose2d getLeftStartingPose() {
        return isBlueAlliance() ? LEFT_STARTING_POSE_BLUE : LEFT_STARTING_POSE_RED;
    }

    public static Pose2d getRightStartingPose() {
        return isBlueAlliance() ? RIGHT_STARTING_POSE_BLUE : RIGHT_STARTING_POSE_RED;
    }

    public static Pose2d getLeftStationPickup() {
        return isBlueAlliance() ? LEFT_STATION_PICKUP_POSE_BLUE : LEFT_STATION_PICKUP_POSE_RED;
    }

    public static Pose2d getRightStationPickup() {
        return isBlueAlliance() ? RIGHT_STATION_PICKUP_POSE_BLUE : RIGHT_STATION_PICKUP_POSE_RED;
    }

    public static Pose2d getDesiredPointToDriveToForScoring(
            int tagID) {
        return getDesiredPointToDriveToForScoring(tagID, 0.0);
    }

    public static Pose2d getDesiredPointToDriveToForScoring(
            int tagID,
            double distanceFromFinalScoringPose) {

        if (tagID >= FieldConstants.MIN_TAG_ID && tagID <= FieldConstants.MAX_TAG_ID) {
            Pose2d tagPose = getTagPose(tagID).toPose2d();
            Pose2d transformedPose = Pose2d.kZero;
            return transformedPose;
        } else {
            return Pose2d.kZero;
        }
    }
}
