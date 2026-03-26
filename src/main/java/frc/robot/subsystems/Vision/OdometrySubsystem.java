package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.LimelightHelpers;
import frc.robot.utilities.LimelightHelpers.PoseEstimate;
import java.util.Optional;

public class OdometrySubsystem extends SubsystemBase {
  private static final String LIMELIGHT_RIGHT = "limelight-right";
  private static final String LIMELIGHT_LEFT = "limelight-left";

  // Thresholds for pose quality
  private static final int MIN_TAG_COUNT = 1; // Minimum tags required for pose update
  private static final double MAX_ROTATION_RATE_DPS = 360.0; // degrees per second
  private SwerveSubsystem m_swerveDrive;
  public VisionSubsystemV2 limelightRight;
  public VisionSubsystemV2 limelightLeft;
  private double m_robotAngularVelocityDPS = 0.0; // robot angular velocity in degrees per second

  // Constructor for normal operation (requires SwerveSubsystem)
  public OdometrySubsystem(SwerveSubsystem swerveDrive) {
    m_swerveDrive = swerveDrive;
    try {
      limelightRight = new VisionSubsystemV2(m_swerveDrive, LIMELIGHT_RIGHT, "LLR");
      limelightLeft = new VisionSubsystemV2(m_swerveDrive, LIMELIGHT_LEFT, "LLL");
    } catch (Exception e) {
      // In test environment, cameras may not initialize
      limelightRight = null;
      limelightLeft = null;
    }
  }

  // Constructor for testing (no SwerveSubsystem required)
  public OdometrySubsystem() {
    m_swerveDrive = null;
    limelightRight = null;
    limelightLeft = null;
  }

  @Override
  public void periodic() {
    // Get pose from each camera and use the best one to update the robot's pose
    Optional<Pose2d> bestPose = Optional.ofNullable(getBestRobotPose());
    if (bestPose.isPresent() && m_swerveDrive != null) {
      double currentTime = Timer.getFPGATimestamp();
      m_swerveDrive.getSwerveDrive().addVisionMeasurement(bestPose.get(), currentTime);
    }
  }

  /**
   * Gets the best robot pose estimate from the two Limelight cameras.
   *
   * <p>Selection criteria: - Requires at least MIN_TAG_COUNT tags visible in the camera - Rejects
   * if robot angular velocity exceeds MAX_ROTATION_RATE_DPS - Selects camera with highest tag count
   * - If tag counts are equal, selects based on composite quality metric (span + area - distance)
   *
   * @return Pose2d of best estimate, or null if no valid pose available
   */
  public Pose2d getBestRobotPose() {
    // Check robot rotation rate constraint
    if (Math.abs(m_robotAngularVelocityDPS) > MAX_ROTATION_RATE_DPS) {
      return null; // Don't update when rotating too fast
    }

    // Get pose estimates from both cameras
    PoseEstimate rightEstimate = getPoseEstimateFromCamera(LIMELIGHT_RIGHT);
    PoseEstimate leftEstimate = getPoseEstimateFromCamera(LIMELIGHT_LEFT);

    // Filter out estimates with insufficient tags
    if (rightEstimate != null && rightEstimate.tagCount < MIN_TAG_COUNT) {
      rightEstimate = null;
    }
    if (leftEstimate != null && leftEstimate.tagCount < MIN_TAG_COUNT) {
      leftEstimate = null;
    }

    // If neither camera has valid data, return null
    if (rightEstimate == null && leftEstimate == null) {
      return null;
    }

    // If only one camera has valid data, use it
    if (rightEstimate == null) {
      return leftEstimate.pose;
    }
    if (leftEstimate == null) {
      return rightEstimate.pose;
    }

    // Both cameras have valid data; select the better one
    return selectBestEstimate(rightEstimate, leftEstimate).pose;
  }

  /**
   * Gets pose estimate from a specific Limelight camera using LimelightHelpers.
   *
   * <p>Uses MegaTag2 pose estimation with WPILib Blue alliance coordinates.
   *
   * @param cameraName name of the Limelight camera
   * @return PoseEstimate with quality metrics, or null if data unavailable
   */
  private PoseEstimate getPoseEstimateFromCamera(String cameraName) {
    try {
      return LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName);
    } catch (Exception e) {
      return null;
    }
  }

  /**
   * Selects the better pose estimate based on quality metrics.
   *
   * <p>Priority: 1. Higher tag count 2. If equal tag count, use composite quality metric: (tagSpan
   * + avgArea) / avgDist - Larger span = better (more tags spread out) - Larger area = better (tags
   * more visible) - Smaller distance = better (tags closer, more accurate)
   *
   * @param right right camera estimate
   * @param left left camera estimate
   * @return the better estimate
   */
  private PoseEstimate selectBestEstimate(PoseEstimate right, PoseEstimate left) {
    // First criterion: higher tag count
    if (right.tagCount > left.tagCount) {
      return right;
    }
    if (left.tagCount > right.tagCount) {
      return left;
    }

    // Second criterion: composite quality metric when tag counts are equal
    double rightQuality = (right.tagSpan + right.avgTagArea) / Math.max(right.avgTagDist, 0.1);
    double leftQuality = (left.tagSpan + left.avgTagArea) / Math.max(left.avgTagDist, 0.1);

    return rightQuality >= leftQuality ? right : left;
  }

  /**
   * Sets the robot's angular velocity (for testing and constraint checking).
   *
   * @param velocityDPS angular velocity in degrees per second
   */
  public void setRobotAngularVelocity(double velocityDPS) {
    m_robotAngularVelocityDPS = velocityDPS;
  }
}
