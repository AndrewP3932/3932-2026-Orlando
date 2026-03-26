package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.Timeout;

public class DriveXMetersAtYDegrees extends Command {
  private final double distanceMeters;
  private final double speedMetersPerSecond;
  private double dist = 0.0;
  private final SwerveSubsystem swerve;
  private double angleDegrees;
  private Timeout timer = new Timeout();
  private Pose2d startingPose;
  PathConstraints constraints;

  // private Pose2d goalPose;
  // private double goalRot;

  public DriveXMetersAtYDegrees(
      SwerveSubsystem swerve,
      double distanceMeters,
      double speedMetersPerSecond,
      double angleDegrees) {
    this.distanceMeters = distanceMeters;
    this.speedMetersPerSecond = speedMetersPerSecond;
    this.swerve = swerve;
    this.angleDegrees = angleDegrees;
  }

  @Override
  public void initialize() {
    logf(
        "Starting Drive Dist:%.2f meters Speed:%.2f m/s angle:%.2f",
        distanceMeters, speedMetersPerSecond, angleDegrees);
    timer.setTimeout(5.0);
    // Get the current robot pose
    Pose2d currentPose = swerve.getPose();
    startingPose = currentPose;

    // Current heading (robot orientation)
    Rotation2d currentHeading = currentPose.getRotation();

    // Direction y degrees relative to current heading
    Rotation2d driveDirection = currentHeading.plus(Rotation2d.fromDegrees(angleDegrees));

    // Target translation: 2 meters in the desired direction
    Translation2d relativeVector = new Translation2d(distanceMeters, driveDirection);

    // Target pose: current position + relative vector, same rotation
    Pose2d targetPose =
        new Pose2d(currentPose.getTranslation().plus(relativeVector), currentHeading);

    // Define path constraints (adjust values based on your robot's capabilities)
    constraints =
        new PathConstraints(
            speedMetersPerSecond, // Max velocity (m/s) - tune lower for more control
            .25, // Max acceleration (m/s^2)
            1.0, // Max angular velocity (rad/s)
            1.0 // Max angular acceleration (rad/s^2)
            );
    logf("Drive to start:%s target:%s", startingPose.toString(), targetPose.toString());
    // swerve.driveToPoseCon(targetPose, constraints);
    swerve.driveToPose(targetPose).schedule();
  }

  @Override
  public void execute() {
    dist = startingPose.getTranslation().getDistance(swerve.getPose().getTranslation());
    if (Robot.getCount() % 5 == 0) {
      logf("Distance traveled:%.3f pose:%s", dist, swerve.getPose().getTranslation().toString());
    }
  }

  @Override
  public boolean isFinished() {
    if (dist >= distanceMeters || timer.isTimedOut()) {
      logf("Finished Dist:%.3f", dist);
      swerve.stop();
      return true;
    }
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) {
      logf("DriveXMetersAtYDegrees interrupted after traveling %.2f meters", dist);
    } else {
      logf(
          "DriveXMetersAtYDegrees completed successfully, dist:%.3f Angle:%.2f",
          dist, swerve.getPose().getRotation().getDegrees());
    }
  }
}
