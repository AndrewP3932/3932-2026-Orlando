package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import java.util.List;
import java.util.Optional;

public class DriveToNearestTag extends Command {
  int nearestTag;
  SwerveSubsystem swerve;
  Pose2d robotPose;
  AprilTagFieldLayout fieldLayout;
  List<AprilTag> tagIdsRaw;
  int[] tagIds;
  Pose2d nearestPose;

  // private Command pathFollowingCommand;

  public DriveToNearestTag(SwerveSubsystem swerve) {
    this.swerve = swerve;
    addRequirements(swerve);

    try {
      fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    } catch (Exception e) {
      fieldLayout = null;
    }

    tagIdsRaw = fieldLayout.getTags();

    tagIds = new int[tagIdsRaw.size()];

    for (int tags = 0; tags < tagIdsRaw.size(); tags++) {
      tagIds[tags] = tagIdsRaw.get(tags).ID;
    }
  }

  @Override
  public void initialize() {

    robotPose = swerve.getPose();
    nearestTag = -1;
    double nearestDistance = Double.MAX_VALUE;

    Pose2d tagPose2d;
    Optional<Pose3d> tagPose;
    double distance;

    for (int id = 0; id < tagIds.length - 1; id++) {
      tagPose = fieldLayout.getTagPose(tagIds[id]);
      tagPose2d = tagPose.get().toPose2d();
      distance = robotPose.getTranslation().getDistance(tagPose2d.getTranslation());
      if (distance < nearestDistance) {
        nearestDistance = distance;
        nearestTag = tagIds[id];
        nearestPose = tagPose2d;
      }
    }
    logf("Nearest Tag ID:%d Pose:%s ", nearestTag, nearestPose);
    swerve.driveToPose(nearestPose).schedule();
  }
}
