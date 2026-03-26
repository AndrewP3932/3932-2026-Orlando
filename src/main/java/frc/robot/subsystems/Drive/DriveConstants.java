package frc.robot.subsystems.Drive;

import edu.wpi.first.math.util.Units;

public class DriveConstants {
  public static final double MAX_SPEED = Units.feetToMeters(4.5);
  ; // meters per second
  public static final double MAX_ANGULAR_VELOCITY = Math.PI; // radians per second

  public static final double DEADBAND = 0.08;
}
