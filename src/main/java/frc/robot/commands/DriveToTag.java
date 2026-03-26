package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import java.util.Optional;

public class DriveToTag extends Command {
  int tag;
  AprilTagFieldLayout fieldLayout;
  Pose2d newPose;
  boolean finished = false;
  SwerveSubsystem swerve;
  int myCount = 0;

  StructPublisher<Pose2d> publisher =
      NetworkTableInstance.getDefault().getStructTopic("MyPose", Pose2d.struct).publish();

  StructArrayPublisher<Pose2d> arrayPublisher =
      NetworkTableInstance.getDefault().getStructArrayTopic("MyPoseArray", Pose2d.struct).publish();

  // tag -- > 0 drive to that tag, 0 - drive to visible tag,
  public DriveToTag(SwerveSubsystem swerve, int driveToTag) {
    this.tag = (int) driveToTag;
    this.swerve = swerve;
    addRequirements(swerve);

    try {
      // Load the default field layout (2025 FRC field)
      fieldLayout =
          AprilTagFieldLayout.loadField(
              AprilTagFields.k2026RebuiltWelded); // Or kDefaultField for the
      // current season
    } catch (Exception e) {
      // Handle error: e.g., log or use a fallback layout
      fieldLayout = null;
    }
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    logf("************* Drive to tag:%d ******************", tag);
    if (tag == 0) {
      logf("****** No Tag to drive to  *******");
      finished = true;
      return;
    }
    myCount = 50;
    finished = false;
    Optional<Pose3d> tagPoseOpt = fieldLayout.getTagPose(tag);
    if (tagPoseOpt.isPresent()) {
      Pose3d tagPose = tagPoseOpt.get();
      Pose2d p2 = tagPose.toPose2d();
      Transform2d backTransform =
          new Transform2d(
              new Translation2d(.25, -.2),
              new edu.wpi.first.math.geometry.Rotation2d(Math.PI - .3) // 180 degreeo rotation
              );
      backTransform =
          new Transform2d(
              new Translation2d(0, 0),
              new edu.wpi.first.math.geometry.Rotation2d(Math.PI) // 180 degreeo rotation
              );
      newPose = p2.transformBy(backTransform);
      logf("Drive to Tag %d pose:%s ", tag, newPose.toString());
      publisher.set(p2);
    } else {
      logf("Tag ID %d not found in field layout.", tag);
    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    myCount--;
    if (myCount < 0) {
      logf("Timeout before reaching tag");
      finished = true;
    }
    swerve.driveToPose(newPose).schedule();
    //  if (useLimelight) {
    //   // This must be redone i.e. update robot pose with limelight
    //   // PoseEstimate pe =
    //   // LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
    //   // distToTarget = pe.avgTagDist;
    //   // Pose2d robotPose = LimelightHelpers.getBotPose2d("limelight");
    //   // Pose2d fieldPose = LimelightHelpers.getBotPose2d_wpiBlue("limelight");
    //   tx = LimelightHelpers.getTX("limelight");
    //   ty = LimelightHelpers.getTY("limelight");
    //   tag = (int) LimelightHelpers.getFiducialID("limelight");
    //   logf("LimeLight data id:%.0f tx:%.3f ty:%.3f", tag, tx, ty);
    //   // hasTarget = LimelightHelpers.getTV("limelight");
    //   // Rotation2d r = new Rotation2d(Math.PI / 8);
    //   // Pose2d p2 = new Pose2d(tx, ty, r);
    //   if (tag <= 0) {
    //     logf("****** No Tag to drive to  *******");
    //     finished = true;
    //     return;
    //   }
    // } else {

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    logf("Complete drive to tag interupted:%b", interrupted);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return finished;
  }
}
