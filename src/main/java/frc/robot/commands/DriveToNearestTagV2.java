package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.Timeout;
import java.util.List;
import java.util.Optional;

public class DriveToNearestTagV2 extends Command {
  int nearestTag;
  SwerveSubsystem swerve;
  Pose2d robotPose;
  AprilTagFieldLayout fieldLayout;
  List<AprilTag> tagIdsRaw;
  int[] tagIds;
  Pose2d nearestPose;
  private Pose2d currentPose;
  // private Pose2d goalPose;
  // private double goalRot;

  private Timeout timer = new Timeout();

  private int waitAferFinish = 0;

  // Tolerances
  private static final Translation2d TRANSLATION_TOLERANCE = new Translation2d(0.06, 0.06); // ~3cm
  private static final Rotation2d ROTATION_TOLERANCE = Rotation2d.fromDegrees(2);
  private Rotation2d rotError;
  private Translation2d transError;

  public DriveToNearestTagV2(SwerveSubsystem swerve) {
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

    timer.setTimeout(5);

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
    logf(
        "Nearest tag:%d at distance:%.2f pose:%s",
        nearestTag, nearestDistance, nearestPose.toString());
    swerve.driveToPose(nearestPose).schedule();
  }

  @Override
  public void execute() {
    // swerve.driveToPose(nearestPose);

    currentPose = swerve.getPose();
    // Calculate error to the goal pose
    // e.g. 1.0m in front of speaker tag + correct rotation

    transError = nearestPose.relativeTo(currentPose).getTranslation();
    rotError = nearestPose.getRotation().minus(currentPose.getRotation());

    if (Robot.getCount() % 20 == 0) {
      logf(
          "Pose: %s trans err:%.3f rot err:%.3f",
          currentPose.toString(), transError.getNorm(), rotError.getDegrees());
    }
  }

  @Override
  public boolean isFinished() {
    if (waitAferFinish > 0) {
      waitAferFinish--;
      if (waitAferFinish == 0) {
        logf("DriveToPose wait after finish complete");
        return true;
      }
      return false;
    }
    // currentPose = swerve.getPose();
    // transError = goalPose.getTranslation().minus(currentPose.getTranslation());
    // rotError = goalPose.getRotation().minus(currentPose.getRotation());
    boolean tranFinished = Math.abs(transError.getNorm()) < TRANSLATION_TOLERANCE.getNorm();
    boolean rotFinished = Math.abs(rotError.getDegrees()) < ROTATION_TOLERANCE.getDegrees();
    boolean finished = (tranFinished && rotFinished) || timer.isTimedOut();
    if (finished) {
      waitAferFinish = 20; // wait 20 cycles (0.4s) after finishing before stopping
      return false;
    }
    return finished;
  }

  @Override
  public void end(boolean interupted) {
    logf("DriveToNearestTag end interupted:%b", interupted);
  }
}
