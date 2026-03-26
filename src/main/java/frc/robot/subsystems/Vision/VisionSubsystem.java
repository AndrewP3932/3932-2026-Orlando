package frc.robot.subsystems.Vision;

import static edu.wpi.first.units.Units.Meters;
import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.LimelightHelpers;
import java.util.Optional;

/** FRC robot code to interface with Limelight and display pose data. */
public class VisionSubsystem extends SubsystemBase {
  private String m_systemName = "";
  // Initial Limelight camera does not need a name for lookup
  private String m_cameraName = "limelight-rear";
  private String m_shortName = "R_";
  private int cyclecount = 0;

  private final SwerveSubsystem m_swerveDrive; // Your SwerveDrive class

  private static final AprilTagFieldLayout m_fieldLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

  StructPublisher<Pose2d> publisher =
      NetworkTableInstance.getDefault()
          .getStructTopic(m_shortName + ":MyPose", Pose2d.struct)
          .publish();

  public VisionSubsystem(SwerveSubsystem swerveDrive, String cameraName, String shortName) {
    try {
      m_swerveDrive = swerveDrive;
      m_cameraName = cameraName;
      m_systemName = cameraName;
      m_shortName = shortName;
      LimelightHelpers.SetIMUMode(m_cameraName, 3);
      setName(m_systemName);
    } catch (Exception e) {
      throw new RuntimeException(
          "Failed to load AprilTag field layout for:" + m_cameraName + "-" + e.getMessage());
    }
  }

  public static class NoValidPoseException extends Exception {
    public NoValidPoseException(String msg) {
      super("Pose unavailable: " + msg);
    }
  }

  @Override
  public void periodic() {
    try {
      _updateSmartDashboard();
      _updateServeOdometry();
    } catch (Exception e) {
      logf("Error in VisionSubsystem periodic: %s", e.getMessage());
    }
  }

  String visionResult;
  public String getVisionResult() {
    return visionResult;
  }

  private void _updateServeOdometry() throws NoValidPoseException {
    Pose2d pose = getRobotPose().orElseThrow();
    // Get the timestamp of the measurement from the Limelight (latency)
    // 'tstamp' is the pipeline latency plus capture latency
    double latencySeconds =
        LimelightHelpers.getLimelightNTTable(m_cameraName).getEntry("tstamp").getDouble(0.0)
            / 1000.0;
    double currentTime = Timer.getFPGATimestamp();
    double imageCaptureTime = currentTime - latencySeconds;

    // Add the vision measurement to the SwerveDrive pose estimator
    // You can optionally tune standard deviations here; see YAGSL docs for "Tuning
    // out Drift"
    int tagCount = LimelightHelpers.getTargetCount(m_cameraName);
    if (tagCount > 0 && (pose.getX() != 0 || pose.getY() != 0)) {
      cyclecount++;
      if (cyclecount >= 5) {
        m_swerveDrive.getSwerveDrive().addVisionMeasurement(pose, imageCaptureTime);
        // pose.getRotation().getDegrees()
       visionResult = String.format("%s X:%.2f Y:%.2f ",
         m_shortName, pose.getMeasureX().in(Meters),  pose.getMeasureY().in(Meters));
        cyclecount = 0;
      }
    }
      else {
        cyclecount = 0;
    }
  }

  /**
   * Get the current robot pose on the field.
   *
   * @throws NoValidPoseException when no valid pose is available
   * @return Optional<Pose2d> of the robot's position relative to the field
   */
  public Optional<Pose2d> getRobotPose() throws NoValidPoseException {
    try {
      return Optional.of(LimelightHelpers.getBotPose2d_wpiBlue(m_cameraName));
    } catch (Exception e) {
      throw new NoValidPoseException(e.getMessage());
    }
  }

  public Optional<Pose2d> getTargetPose() {
    try {
      if (LimelightHelpers.getTV(m_cameraName)) {
        int targetID = (int) LimelightHelpers.getFiducialID(m_cameraName);
        Pose2d tagPose = m_fieldLayout.getTagPose(targetID).orElseThrow().toPose2d();
        return Optional.of(tagPose);
      }
      return Optional.empty();
    } catch (Exception e) {
      logf("Cannot find valid target: %s", e.getMessage());
      return Optional.empty();
    }
  }

  public Optional<Pose2d> getCurrentTargetPose() {
    try {
      if (LimelightHelpers.getTV(m_cameraName)) {
        int targetID = (int) LimelightHelpers.getFiducialID(m_cameraName);
        Pose2d tagPose = m_fieldLayout.getTagPose(targetID).orElseThrow().toPose2d();
        return Optional.of(tagPose);
      }
      return Optional.empty();
    } catch (Exception e) {
      logf("Cannot find valid target: %s", e.getMessage());
      return Optional.empty();
    }
  }

  /**
   * Resets the robot's orientation in the Limelight's pose estimation to zero. This can be used to
   * correct for any drift in the Limelight's orientation estimation over time. Note that this does
   * not affect the robot's actual orientation or the SwerveDrive's odometry; it only resets the
   * reference
   */
  public void resetVisionOrientation() {
    LimelightHelpers.SetRobotOrientation(m_cameraName, 0, 0, 0, 0, 0, 0);
  }

  private void _updateSmartDashboard() throws NoValidPoseException {
    // update robot pose
    Pose2d pose = getRobotPose().orElseThrow();
    publisher.set(pose);
    if (Robot.limitSmart) {
      SmartDashboard.putNumber(m_shortName + ":PoseX", pose.getX());
      SmartDashboard.putNumber(m_shortName + ":PoseY", pose.getY());
      SmartDashboard.putNumber(m_shortName + ":PoseR", pose.getRotation().getDegrees());
      SmartDashboard.putNumber(
          m_shortName + ":Tags", LimelightHelpers.getTargetCount(m_cameraName));
    }

    // update tag target info
    if (LimelightHelpers.getTV(m_cameraName)) {
      int tagID = (int) LimelightHelpers.getFiducialID(m_cameraName);
      SmartDashboard.putNumber(m_shortName + ":ID", tagID);
      Pose2d tagPose = m_fieldLayout.getTagPose(tagID).orElseThrow().toPose2d();
      // if (Robot.count % 250 == 100) {
      //   logf(
      //       m_shortName + ":tag:%d Pose x:%.3f y:%.3f angle:%.3f delta x:%.3f y:%.3f angle:%.2f",
      //       tagID,
      //       pose.getX(),
      //       pose.getY(),
      //       pose.getRotation().getDegrees(),
      //       pose.getX() - tagPose.getX(),
      //       pose.getY() - tagPose.getY(),
      //       tagPose.getRotation().getDegrees());

      //   SmartDashboard.putNumber(m_shortName + ":TagPX", tagPose.getX());
      //   SmartDashboard.putNumber(m_shortName + ":TagPY", tagPose.getY());
      //   SmartDashboard.putNumber(m_shortName + ":TagPR", tagPose.getRotation().getDegrees() % 360);
      // }
    }
  }

  // Disabled 100-200
  // Enables
  public void setThrotle(int throtle) {
    LimelightHelpers.SetThrottle(m_cameraName, throtle);
  }
}
