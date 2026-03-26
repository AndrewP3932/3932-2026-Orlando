package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.Timeout;

public class MyDriveToPose extends Command {
  private final SwerveSubsystem swerve;
  private Timeout timer = new Timeout();
  private Pose2d currentPose;
  private Pose2d goalPose;
  private double goalRot;
  private int waitAferFinish = 0;

  // Tolerances
  private static final Translation2d TRANSLATION_TOLERANCE = new Translation2d(0.06, 0.06); // ~3cm
  private static final Rotation2d ROTATION_TOLERANCE = Rotation2d.fromDegrees(2);
  private Rotation2d rotError;
  private Translation2d transError;

  // PIDS
  private final PIDController xController = new PIDController(8.0, 0, 0.0); // tune these!
  private final PIDController yController = new PIDController(8.0, 0, 0.0);
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          40.0,
          .0,
          0,
          new TrapezoidProfile.Constraints(10.0 * Math.PI, 4.0 * Math.PI)); // max ~540 deg/s

  // Speaker center tag (blue = 7, red = 8) ? 1.0 meter in front, facing the tag
  AprilTagFieldLayout fieldLayout;
  boolean driveDistanceMode = false;
  double driveDistance = 0.0;
  double driveAngle = 0.0;
  int tag = 0; // Tag to
  Pose2d offset = null;

  public MyDriveToPose(SwerveSubsystem swerve, Pose2d targetPose) {
    this.swerve = swerve;
    this.goalPose = targetPose;
    addRequirements(swerve);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  public MyDriveToPose(SwerveSubsystem swerve, int tag, Pose2d offset) {
    this.swerve = swerve;
    this.tag = tag;
    this.offset = offset;
    addRequirements(swerve);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  public MyDriveToPose(SwerveSubsystem swerve, double driveDistance, double angleDegrees) {
    this.swerve = swerve;
    this.driveDistanceMode = true;
    this.driveDistance = driveDistance;
    this.driveAngle = angleDegrees;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void initialize() {
    xController.reset();
    yController.reset();
    thetaController.reset(swerve.getPose().getRotation().getRadians());
    if (driveDistanceMode) {
      // Calculate goal pose based on current pose + distance/angle
      Pose2d currentPose = swerve.getPose();
      double angleRad = Units.degreesToRadians(driveAngle);
      double goalX = currentPose.getX() + driveDistance * Math.cos(angleRad);
      double goalY = currentPose.getY() + driveDistance * Math.sin(angleRad);
      goalPose = new Pose2d(goalX, goalY, currentPose.getRotation());
    }
    if (tag > 0) {
      fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
      var tagPoseOpt = fieldLayout.getTagPose(tag);
      Pose2d tagPose = tagPoseOpt.get().toPose2d();
      goalPose =
          tagPose.transformBy(
              new edu.wpi.first.math.geometry.Transform2d(
                  offset.getTranslation(), offset.getRotation()));
      logf("DriveToPose: Driving to tag %d pose:%s ", tag, goalPose.toString());
    }
    goalRot = goalPose.getRotation().getRadians();
    timer.setTimeout(5);
    logf(
        "DriveToPose starting to x:%.2f y:%.2f rot:%.2f",
        goalPose.getX(), goalPose.getY(), goalPose.getRotation().getDegrees());
  }

  @Override
  public void execute() {
    currentPose = swerve.getPose();

    // Calculate error to the goal pose
    // e.g. 1.0m in front of speaker tag + correct rotation

    transError = goalPose.relativeTo(currentPose).getTranslation();
    rotError = goalPose.getRotation().minus(currentPose.getRotation());

    double xFF = 0; // optional feed-forward if you want
    double yFF = 0;
    double rotFF = 1.5;

    double xSpeed = xController.calculate(currentPose.getX(), goalPose.getX()) + xFF;
    double ySpeed = yController.calculate(currentPose.getY(), goalPose.getY()) + yFF;
    double currentRot = currentPose.getRotation().getRadians();
    double rotSpeed = 0;
    if (Math.abs(goalRot - currentRot) > Units.degreesToRadians(.5)) {
      rotSpeed = thetaController.calculate(currentRot, goalRot) * rotFF;
    }
    if (Robot.getCount() % 5 == 0) {
      logf(
          "DriveToPose xSpeed:%.2f ySpeed:%.2f err:%.2f rot pos:%.2f sp:%.2f err:%.2f",
          xSpeed,
          ySpeed,
          transError.getNorm(),
          currentPose.getRotation().getDegrees(),
          rotSpeed,
          rotError.getDegrees());
    }
    swerve.drive(new Translation2d(xSpeed, ySpeed), rotSpeed, true); // field-oriented = true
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
  public void end(boolean interrupted) {
    logf(
        "DriveToPose %.6f seconds x:%.2f y:%.2f r:%.2f trans err:%.3f rot error:%.3f interrupted:%b",
        timer.timeSinceInitializedSeconds(),
        currentPose.getX(),
        currentPose.getY(),
        currentPose.getRotation().getDegrees(),
        transError.getNorm(),
        rotError.getDegrees(),
        interrupted);
    swerve.stop();
  }
}
