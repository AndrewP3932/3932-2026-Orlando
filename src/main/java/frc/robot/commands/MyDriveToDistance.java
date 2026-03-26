package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.Timeout;

public class MyDriveToDistance extends Command {
  private double distanceMeters;
  private double speedMPS;
  private double angleDegrees;
  private Timeout timer = new Timeout();
  private SwerveSubsystem swerve;
  private Pose2d startingPose;
  private double dist = 0.0;
  private PIDController controller;

  public MyDriveToDistance(SwerveSubsystem swerve, double distanceMeters, double speedMps) {
    this.distanceMeters = distanceMeters;
    this.speedMPS = speedMps;
    this.angleDegrees = 0.0;
    this.swerve = swerve;
    addRequirements(this.swerve);
  }

  @Override
  public void initialize() {
    logf(
        "Starting Drive Dist:%.2f meters Speed:%.2f m/s angle:%.2f",
        distanceMeters, speedMPS, angleDegrees);
    timer.setTimeout(5.0);
    // Get the current robot pose
    // swerve.resetOdometry(new Pose2d(swerve.getPose().getTranslation(), new Rotation2d()));
    // swerve.driveFieldOriented(new ChassisSpeeds(speedMPS, 0, 0));
    // swerve.drive(new ChassisSpeeds(speedMPS, 0, 0));
    startingPose = swerve.getPose();
    controller = new PIDController(4.0, 0.0, 0.0);
    controller.setTolerance(.1);
    controller.setSetpoint(distanceMeters);
  }

  @Override
  public void execute() {

    dist = startingPose.getTranslation().getDistance(swerve.getPose().getTranslation());
    double translationVal = MathUtil.clamp(controller.calculate(dist, 1), -0.5, 0.5);
    logf("Dist:%.3f speed:%.3f Tolerance: %b", dist, translationVal, controller.atSetpoint());
    swerve.drive(new Translation2d(translationVal, 0.0), 0.0, true);
  }

  @Override
  public boolean isFinished() {
    // Measure distance traveled from wherever we started th    dist =
    // startingPose.getTranslation().getDistance(swerve.getPose().getTranslation());e command
    dist = startingPose.getTranslation().getDistance(swerve.getPose().getTranslation());
    if (Robot.getCount() % 10 == 0) {
      logf("Drive dist: %.2f / %.2f ", dist, distanceMeters);
    }
    return dist >= distanceMeters || timer.isTimedOut();
  }

  @Override
  public void end(boolean interrupted) {
    logf("Finished Drive interrupted:%b timeOut:%b", interrupted, timer.isTimedOut());
    swerve.driveFieldOriented(new ChassisSpeeds(0, 0, 0));
  }

  // public Command createDriveToDistanceCommand(SwerveSubsystem swerveDrive,
  // double distanceMeters, double speedMps) {
  // return Commands.runOnce(() -> {
  // // Optional: reset odometry to 0 rotation at start of command (keeps
  // direction clean)
  // swerveDrive.resetOdometry(new Pose2d(swerveDrive.getPose().getTranslation(),
  // new Rotation2d()));
  // })
  // .andThen(Commands.print("Drive to distance"))
  // .andThen(Commands.run(() -> {
  // // Drive forward in current heading (field relative if you set the flag)
  // swerveDrive.driveFieldOriented(new ChassisSpeeds(speedMps, 0, 0)); // or use
  // .drive() with fieldRelative = true
  // }))
  // .until(() -> {
  // // Measure distance traveled from wherever we started the command
  // return swerveDrive.getPose().getTranslation().getNorm() >= distanceMeters;
  // })
  // .withTimeout(5.0); // safety timeout in case something goes wrong
  // }
}
