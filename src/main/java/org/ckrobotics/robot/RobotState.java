package org.ckrobotics.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import org.ckrobotics.robot.constants.Constants;
import org.ckrobotics.robot.constants.FieldConstants;
import org.littletonrobotics.junction.Logger;
import org.unicore.lib.swerve.SwerveSubsystem.SwerveDriveObservation;
import org.unicore.lib.vision.VisionSubsystem.AprilTagObservation;

import java.util.ArrayList;
import java.util.List;

public class RobotState {
    private static RobotState instance;

    public static RobotState getInstance() {
        if (instance == null) {
            instance = new RobotState();
        }
        return instance;
    }

    private final List<AprilTagObservation> aprilTagObservations = new ArrayList<>();
    private Pose2d robotToFieldFromSwerveDriveOdometry = new Pose2d();
    private ChassisSpeeds robotChassisSpeeds = new ChassisSpeeds();

    public void addVisionObservation(AprilTagObservation... observations) {
        aprilTagObservations.clear();

        for (var observation : observations) {
            // TODO: Add anything high-level that needs to be processed from observations
            aprilTagObservations.add(observation);
        }
    }

    public void addPoseObservation(SwerveDriveObservation observation) {
        this.robotToFieldFromSwerveDriveOdometry = observation.robotPose();
        this.robotChassisSpeeds = observation.robotSpeeds();
    }

    public List<AprilTagObservation> getAprilTagObservations() {
        return aprilTagObservations;
    }

    public Pose2d getRobotPoseFromSwerveDriveOdometry() {
        return robotToFieldFromSwerveDriveOdometry;
    }

    public ChassisSpeeds getRobotChassisSpeeds() {
        return robotChassisSpeeds;
    }

    public Rotation2d getClosest90Degrees() {
        double[] list = {90, 180, -90, 0};
        double desiredRotation = 0;
        for (double e : list) {
            var rotation = Rotation2d.fromDegrees(e);
            if (robotToFieldFromSwerveDriveOdometry
                                    .getRotation()
                                    .minus(rotation)
                                    .getDegrees()
                            < 45.0
                    && robotToFieldFromSwerveDriveOdometry
                                    .getRotation()
                                    .minus(rotation)
                                    .getDegrees()
                            >= -45.0) {
                desiredRotation = e;
            }
        }
        Logger.recordOutput("RobotState/Closest90DegreeAngle", desiredRotation);
        return Rotation2d.fromDegrees(desiredRotation);
    }

    public int getClosestTagId() {
        var pose = RobotState.getInstance().getRobotPoseFromSwerveDriveOdometry();
        List<Pose2d> possiblePoses = List.of();
        int correctTagID = 0;

        if (FieldConstants.isBlueAlliance()) {
            possiblePoses = Constants.HubConstants.blueAlliancePoseToTagIDsMap.keySet().stream()
                    .toList();
            correctTagID = Constants.HubConstants.blueAlliancePoseToTagIDsMap.get(pose.nearest(possiblePoses));

        } else {
            possiblePoses = Constants.HubConstants.redAlliancePoseToTagIDsMap.keySet().stream()
                    .toList();
            correctTagID = Constants.HubConstants.redAlliancePoseToTagIDsMap.get(pose.nearest(possiblePoses));
        }

        return correctTagID;
    }
}
