package frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.utilities.Util.logf;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.subsystems.Indicator.IndicatorSubsystem;
import frc.robot.utilities.Util;

public class PositionSubsystem extends SubsystemBase {
  // Shoot data consists of three columns
  // Distance from Hub in meters
  // Shooter speed in RPM
  // Flap angle in range of .2 to .5

  final int IDX_DIST = 0;
  final int IDX_SPEED = 1;
  final int IDX_FLAP = 2;

  // Back Robot to center of turret raw data from testing on 2/17/2026
  // 18' 8" 1800 rpm p = .05 flap = .3 or 5.6896 -- TESTED ONLY ONCE!
  // 15' 8" 1900 rpm p = .05 flap = .2 or 4.7752 meters
  // 10' 8" 1500 rpm p = .05 flap = .2 or 3.2512 meters
  // 6' 8" 1250 rpm p = .05 flap = .2 or 2.0318 meters

  double[][] shootData = {
    {2.0318, 1325, .2},   // 1250 to 1324 
    {2.865, 1425, .28}, // 1350 to 1425 
    {3.2, 1500, .28},
    {3.6, 1650, .28},
    {3.7, 1650, .3},
    {4.0, 1500, .34},
    {4.3, 1650, .34},
    {4.775, 1700, .34},// 1675 to 1700
    {5.6896, 1750, .34}, // 1700 to 1750
    {7, 1850, .4},
    {8, 2000, .5} // opposite alliance shot
  };

  private Pose2d hubPoseBlue =
      new Pose2d(Meters.of(4.63), Meters.of(4.03), new Rotation2d(Degrees.of(0)));
  private Pose2d hubPoseRed =
      new Pose2d(Meters.of(11.92), Meters.of(4.03), new Rotation2d(Degrees.of(180)));

  private Pose2d neutralRedRight =
      new Pose2d(Meters.of(14.42), Meters.of(6.01), new Rotation2d(Degrees.of(180)));
  private Pose2d neutralRedLeft =
      new Pose2d(Meters.of(14.42), Meters.of(2.01), new Rotation2d(Degrees.of(0)));
  private Pose2d neutralBlueLeft =
      new Pose2d(Meters.of(2.31), Meters.of(6.01), new Rotation2d(Degrees.of(180)));
  private Pose2d neutralBlueRight =
      new Pose2d(Meters.of(2.31), Meters.of(2.01), new Rotation2d(Degrees.of(0)));

  // Transition zone X-coordinates in meters
  private double robotHalfDimension = .3429; // 27 inches / 2 converted to meters
  private double transitionZoneBlueBack = 5.222494 + robotHalfDimension;
  private double transitionZoneBlueFront = 4.028694 - robotHalfDimension;
  private double transitionZoneRedBack = 11.318494 - robotHalfDimension;
  private double transitionZoneRedFront = 12.512294 + robotHalfDimension;

  private Pose2d robotPose;
  private double robotHeading;
  private double deltaX;
  private double deltaY;
  private double targetAngle;
  private double distance;
  private Pose2d target;

  private final double MAX_TURRET_ANGLE_CLOCKWISE = 230;
  private final double MAX_TURRET_ANGLE_COUNTER_CLOCKWISE = -110;

  StructPublisher<Pose2d> publisher =
      NetworkTableInstance.getDefault().getStructTopic("TurretPose", Pose2d.struct).publish();

  private final SwerveSubsystem m_swerve;
  private final IndicatorSubsystem m_indicator;

  private boolean isTargetOverrided = false;

  private String targetName = "";
  private boolean shootOK;
  private double spin = 0;

  private Pose2d turretPose;

  public PositionSubsystem(
      SwerveSubsystem swerve, IndicatorSubsystem indicator, RobotContainer rc) {
    m_swerve = swerve;
    m_indicator = indicator;
  }

   

  private void updateTurretPoseWithOffset() {
    // Define turret position relative to robot center (x, y, z in meters)
    Translation2d turretLocation = new Translation2d(robotPose.getX(), robotPose.getY());
    double robotAngle = robotPose.getRotation().getDegrees();
    Rotation2d turretRotation =
        new Rotation2d(Util.normalizeAngle(targetAngle + 180 + robotAngle) * -3.14 / 180);
    // Rotation2d turretRotation = new Rotation2d((targetAngle + 180 + spin) * -3.14 / 180);
    if (isShootValid()) {
      spin = 0;
    } else {
      spin += 5;
    }
    // Transform2d rearRight = new Transform2d(new Translation2d(-.1397, -.1143), turretRotation);
    Transform2d rearRight = new Transform2d(new Translation2d(-.14, -.121), turretRotation);
    turretPose = new Pose2d(turretLocation, turretRotation);
    Pose2d corner = robotPose.plus(rearRight);
    turretPose = corner;

   Pose2d fixArrow =
        new Pose2d(
            turretPose.getX(),
            turretPose.getY(),
            new Rotation2d()
                .rotateBy(Rotation2d.fromDegrees(robotAngle - targetAngle - 180 + spin)));
    // Log to NetworkTables for AdvantageScope
    publisher.set(fixArrow);
    SmartDashboard.putNumber("Shoot Angle", turretPose.getRotation().getDegrees());
  }

  @Override
  public void periodic() {
    robotPose = m_swerve.getPose();
 updateTurretPoseWithOffset();
    updateTargetPose();

    calculateTurretAngleToTarget(target, Robot.count % 250 == 15, targetName);
    // updateTurretPose();
   
  }

  private void updateTargetPose() {

    if (Robot.isAllianceBlue()) {
      // Blue Side Cases
      target = hubPoseBlue;
      targetName = "HubBlue";
      if (isInNeutualZone()) {

        if (!isTargetOverrided) {

          if (robotPose.getTranslation().getY() < hubPoseBlue.getTranslation().getY()) {
            target = neutralBlueRight;
            targetName = "neutralBlueRight";

          } else if (robotPose.getTranslation().getY() > hubPoseBlue.getTranslation().getY()) {
            target = neutralBlueLeft;
            targetName = "neutralBlueLeft";
          }
        } else {

          if (robotPose.getTranslation().getY() < hubPoseBlue.getTranslation().getY()) {
            target = neutralBlueLeft;
            targetName = "neutralBlueLeft";
          } else if (robotPose.getTranslation().getY() > hubPoseBlue.getTranslation().getY()) {
            target = neutralBlueRight;
            targetName = "neutralBlueRight";
          }
        }
      }
    } else {
      // Red Side Cases
      target = hubPoseRed;
      targetName = "HubRed";
      if (isInNeutualZone()) {

        if (!isTargetOverrided) {

          if (robotPose.getTranslation().getY() < hubPoseRed.getTranslation().getY()) {
            target = neutralRedLeft;
            targetName = "neutralRedLeft";

          } else if (robotPose.getTranslation().getY() > hubPoseRed.getTranslation().getY()) {
            target = neutralRedRight;
            targetName = "neutralRedRight";
          }

        } else {

          if (robotPose.getTranslation().getY() < hubPoseRed.getTranslation().getY()) {
            target = neutralRedRight;
            targetName = "neutralRedRight";

          } else if (robotPose.getTranslation().getY() > hubPoseRed.getTranslation().getY()) {
            target = neutralRedLeft;
            targetName = "neutralRedLeft";
          }
        }
      }
    }
  }

  public boolean isInTransitionZone() {
    double posX = robotPose.getTranslation().getX();
    if (Robot.isAllianceBlue()) {
      return posX > transitionZoneBlueFront && posX < transitionZoneBlueBack;
    } else {
      return posX < transitionZoneRedFront && posX > transitionZoneRedBack;
    }
  }

  public Angle calculateTurretAngleToTarget(Pose2d target, boolean logData, String targetName) {
    robotHeading = robotPose.getRotation().getMeasure().in(Degrees);
    double adjRobotHeading = Util.normalizeAngle(180 - robotHeading);
    deltaX = target.getTranslation().getX() - turretPose.getTranslation().getX();
    deltaY = target.getTranslation().getY() - turretPose.getTranslation().getY();
    double angleRobotToTargetRadians = Math.atan2(deltaY, deltaX);
    double angleRobotToTarget = Math.toDegrees(angleRobotToTargetRadians);
    targetAngle = Util.normalizeAngle(-angleRobotToTarget - adjRobotHeading);
    distance = Math.sqrt(deltaY * deltaY + deltaX * deltaX);
    if (Robot.count % 250 == 15) {
      logf(
          "target Angle:%.2f dist:%.2f rToHub:%.2f rbHead:%.2f adj:%.2f inNetZ:%b inTransZ:%b shotOK:%b %s overRide:%b",
          targetAngle,
          distance,
        
          angleRobotToTarget,
          robotHeading,
          adjRobotHeading,
          isInNeutualZone(),
          isInTransitionZone(),
          isShootValid(),
          targetName,
          isTargetOverrided);
      SmartDashboard.putNumber("Distance to hub", distance);
      SmartDashboard.putBoolean("Override Shot in Neutral Zone", isTargetOverrided);
      // SmartDashboard.putNumber("TargetSpeed", getShooterSpeed().in(RPM));

    }
    SmartDashboard.putNumber("Target Angle", targetAngle);
    return Degrees.of(targetAngle);
  }

  public double getTargetAngle() {
    return Util.normalizeAngle(180 - turretPose.getRotation().getDegrees());
  }

  public double getFlapLevel() {
    return getData(distance, IDX_FLAP);
  }

  public AngularVelocity getShooterSpeed() {
    // Speed is a linear relationship between distance and shooter speed
    AngularVelocity speed = RPM.of(-getData(distance, IDX_SPEED));
    SmartDashboard.putNumber("ShSetP", speed.in(RPM));
    return speed;
  }

  public boolean angleOK(double targetAngle) {
    return   targetAngle <= MAX_TURRET_ANGLE_CLOCKWISE
              && targetAngle > MAX_TURRET_ANGLE_COUNTER_CLOCKWISE;
  }

  public boolean isShootValid() {
    if (isInTransitionZone()) {
      m_indicator.setTransitionLEDColor(true);
      shootOK = false;
    } else {
      shootOK = angleOK(targetAngle);
      m_indicator.setLEDColorForPositioning(shootOK);
    }
    return shootOK;
  }

  public boolean isInNeutualZone() {
    if (Robot.isAllianceBlue()) {
      return robotPose.getTranslation().getX() > target.getTranslation().getX();
    } else {
      return robotPose.getTranslation().getX() < target.getTranslation().getX();
    }
  }

  // Get a linear representation of the data point between two points in the shoot data table
  private double getData(double dist, int type) {
    for (int i = 0; i < shootData.length - 1; i++) {
      if (dist < shootData[i + 1][0]) {
        return map(
            dist,
            shootData[i][IDX_DIST],
            shootData[i + 1][IDX_DIST],
            shootData[i][type],
            shootData[i + 1][type]);
      }
    }
    return shootData[shootData.length - 1][type];
  }

  // x: The input value to be mapped.
  // in_min: The lower bound of the input range.
  // in_max: The upper bound of the input range.
  // out_min: The lower bound of the output range.
  // out_max: The upper bound of the output range.
  public double map(double x, double in_min, double in_max, double out_min, double out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
  }

  public void testMap() {
    // logf("Test Map %.2f", map(4, 0, 5,0, 10));
    logf("Test getData 4.7,1 %.2f", getData(4.7, IDX_SPEED));
    logf("Test getData 4,2 %.2f", getData(4.0, IDX_FLAP));
    for (double d = 2.0; d < 5.8; d += .1) {
      logf("Test dist:%.2f rpm:%.2f flap:%.2f", d, getData(d, IDX_SPEED), getData(d, IDX_FLAP));
    }
  }

  public boolean isHubActive() {
    // Hub is always enabled in autonomous.
    if (DriverStation.isAutonomousEnabled()) {
      return true;
    }
    // At this point, if we're not teleop enabled, there is no hub.
    if (!DriverStation.isTeleopEnabled()) {
      return false;
    }
    // We're teleop enabled, compute.
    double matchTime = DriverStation.getMatchTime();
    String gameData = DriverStation.getGameSpecificMessage();
    // If we have no game data, assume hub is active, as its likely early in teleop.
    if (gameData.isEmpty()) {
      return true;
    }
    boolean redInactiveFirst = false;
    switch (gameData.charAt(0)) {
      case 'R' -> redInactiveFirst = true;
      case 'B' -> redInactiveFirst = false;
      default -> {
        // If we have invalid game data, assume hub is active.
        return true;
      }
    }
    // Shift was is active for blue if red won auto, or red if blue won auto.
    //  Red -> !redInactiveFirst, Blue -> redInactiveFirst;
    boolean shift1Active = Robot.isAllianceBlue() ? redInactiveFirst : !redInactiveFirst;

    if (matchTime > 130) {
      // Transition shift, hub is active.
      return true;
    } else if (matchTime > 105) {
      // Shift 1
      return shift1Active;
    } else if (matchTime > 80) {
      // Shift 2
      return !shift1Active;
    } else if (matchTime > 55) {
      // Shift 3
      return shift1Active;
    } else if (matchTime > 30) {
      // Shift 4
      return !shift1Active;
    } else {
      // End game, hub always active.
      return true;
    }
  }

  public Command notOverrided() {
    return new InstantCommand(() -> isTargetOverrided = false);
  }

  public Command targetOverride() {
    return new InstantCommand(() -> isTargetOverrided = true);
  }
}
