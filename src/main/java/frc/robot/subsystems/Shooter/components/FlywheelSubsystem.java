package frc.robot.subsystems.Shooter.components;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.utilities.Util.logf;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.local.SparkWrapper;

// Front Robot to center of turret
// 15' 8" 1900 rpm p = .05 flap = .2
// 10' 8" 1500 rpm p = .05 flap = .2
// 6' 8" 1250 rpm p = .05 flap = .2

// 18' 8" 1800 rpm p = .05 flap = .3 TESTED ONLY ONCE!

public class FlywheelSubsystem extends SubsystemBase {
  private final String SYSTEM_NAME = "FlywheelShooter";

  public final AngularVelocity SPEED_LOW = RPM.of(-500);
  public final AngularVelocity SPEED_MID = RPM.of(-2000);
  public final AngularVelocity SPEED_HIGH = RPM.of(-1800);

  private final int FLYWHEEL_CANBUS_ID = 11;
  private final int FOLLOW_FLYWHEEL_CANBUS_ID = 10;
  private AngularVelocity targetRPM = RPM.of(0);

  // Gearbox reduction no gear box so gear ratio is 1.
  private final double FLYWHEEL_GEAR_RATIO = 1;

  private final double FLYWHEEL_PID_KP = .3;
  private final double FLYWHEEL_PID_KI = 0.00003;
  private final double FLYWHEEL_PID_KD = 1;

  private final boolean FLYWHEEL_FOLLOW_INVERTED = true;

  private final AngularVelocity FLYWHEEL_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration FLYWHEEL_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(6000);
  private final AngularVelocity FLYWHEEL_TOLERANCE_RATE =
      RPM.of(50); // TODO: Adjust tolearance value

  private final SparkFlex flywheelMotor = new SparkFlex(FLYWHEEL_CANBUS_ID, MotorType.kBrushless);

  SmartMotorControllerConfig flywheelMotorConfig =
      new SmartMotorControllerConfig(this)
          .withFollowers(
              Pair.of(
                  new SparkFlex(FOLLOW_FLYWHEEL_CANBUS_ID, MotorType.kBrushless),
                  FLYWHEEL_FOLLOW_INVERTED))
          .withClosedLoopController(
              FLYWHEEL_PID_KP,
              FLYWHEEL_PID_KI,
              FLYWHEEL_PID_KD,
              FLYWHEEL_MAX_ANGULAR_VELOCITY,
              FLYWHEEL_MAX_ANGULAR_ACCELERATION) // I-zone
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(FLYWHEEL_GEAR_RATIO)))
          .withIdleMode(MotorMode.COAST)
          // .withTelemetry("FlywheelShooterMotor", Robot.verbosity)
          .withStatorCurrentLimit(Amps.of(50))
          .withMotorInverted(true)
          .withClosedLoopRampRate(Seconds.of(0.25))
          .withOpenLoopRampRate(Seconds.of(0.25))
          // .withFeedforward(new SimpleMotorFeedforward(0, 0, 0))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorController smartFlywheelMotor =
      new SparkWrapper(flywheelMotor, DCMotor.getNEO(1), flywheelMotorConfig);

  private final FlyWheelConfig flywheelMechanismConfig =
      new FlyWheelConfig(smartFlywheelMotor).withMOI(Inches.of(4), Pounds.of(1));
  // .withTelemetry("FlywheelShooterMech", Robot.verbosity);

  private final FlyWheel flywheelMechanism = new FlyWheel(flywheelMechanismConfig);

  public FlywheelSubsystem() {
    setName(SYSTEM_NAME);
  }

  public boolean isShooterAtSpeed(AngularVelocity targetRPM) {
    this.targetRPM = targetRPM;
    boolean ok =
        Math.abs(flywheelMechanism.getSpeed().in(RPM) - targetRPM.in(RPM))
            < FLYWHEEL_TOLERANCE_RATE.in(RPM); // Allowable RPM tolerance
    return ok;
  }

  /**
   * Command to disable the shooter flywheel mechanism.
   *
   * @return Command
   */
  public Command cmdDisableShooter() {
    return flywheelMechanism.setSpeed(RPM.of(0));
  }

  public Command cmdSetShooterSpeed(AngularVelocity rpm) {
    return flywheelMechanism.setSpeed(rpm).until(() -> isShooterAtSpeed(rpm));
  }

  public double getShooterSpeed() {
    return flywheelMechanism.getSpeed().in(RPM);
  }

  @Override
  public void simulationPeriodic() {
    flywheelMechanism.simIterate();
  }

  @Override
  public void periodic() {
    if (Robot.limitSmart) {
      flywheelMechanism.updateTelemetry();
      if (Robot.count % 10 == 0) {
        logf(
            "shoot sp:%.2f target:%.2f Delta:%.2f",
            flywheelMechanism.getSpeed().in(RPM),
            targetRPM.in(RPM),
            Math.abs(flywheelMechanism.getSpeed().in(RPM) - targetRPM.in(RPM)));
      }
    }
    SmartDashboard.putNumber("ShootVel", flywheelMechanism.getSpeed().in(RPM));
    SmartDashboard.putNumber(SYSTEM_NAME + ": Current(A)", flywheelMotor.getOutputCurrent());
  }

  public void stopPID() {
    smartFlywheelMotor.stopClosedLoopController();
  }
}
