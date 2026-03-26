package frc.robot.subsystems.Shooter.components;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.wpilibj.Servo;

public class FlapSubsystem {
  // Typical PWM servo channels are 0-9 on the roboRIO
  private final Servo flapServo = new Servo(0);
  // Many FRC-legal/typical servos go from ~0.5ms to ~2.5ms pulse width
  private final double LOWER_FLAP_POS = 0.2;
  private final double UPPER_FLAP_POS = 0.5;
  private boolean flapRaised = false;
  private double lastLevel = 0;

  public FlapSubsystem() {
    // Lower Flap at start of the subsystem
    lowerFlap();
  }

  // Sets servo to fully retracted / starting position
  public void lowerFlap() {
    logf("Lower Shooter Flap:%.2f", LOWER_FLAP_POS);
    flapServo.setPosition(LOWER_FLAP_POS);
    flapRaised = false;
  }

  // Sets servo to fully extended shoot balls with a low trajectory
  public void raiseFlap() {
    logf("Raise Shooter Flap:%.2f", UPPER_FLAP_POS);
    flapServo.setPosition(UPPER_FLAP_POS);
    flapRaised = true;
  }

  // Get current commanded position (0.0-1.0)
  public double getPosition() {
    double pos = flapServo.getPosition();
    logf("Get Flap pos:%.2f", pos);
    return pos;
  }

  public void setFlapLevel(double level) {
    if (level >= LOWER_FLAP_POS && level <= UPPER_FLAP_POS) {
      if (Math.abs(lastLevel - level) > .01) {
        logf("Flap Level:%.5f", level);
        lastLevel = level;
      }
      flapServo.setPosition(level);
      return;
    }
    logf("Error: Setting Flap Level: %.2f", level);
  }

  // Optional: if you prefer angle in degrees
  public void setFlapAngleDegrees(double degrees) {
    // Many FRC servos are ~180* range, but not exactly
    degrees = Math.max(0.0, Math.min(180.0, degrees));
    flapServo.setAngle(degrees);
  }

  public void toggleFlap() {
    if (flapRaised) {
      lowerFlap();
    } else {
      raiseFlap();
    }
  }
}
