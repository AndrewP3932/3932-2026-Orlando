package frc.robot.subsystems.Indexer;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.Constants.RobotConstants.MOTOR_CURRENT_LIMIT;

import com.ctre.phoenix6.hardware.TalonFX;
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
import yams.motorcontrollers.remote.TalonFXWrapper;

public class IndexerSubsystem extends SubsystemBase {

  private final String SYSTEM_NAME = "Indexer";

  // private final double INDEXER_PID_KP = 20;
  // private final double INDEXER_PID_KI = 0.0;
  // private final double INDEXER_PID_KD = 0.0;

  private final double INDEXER_PID_KP = 3;
  private final double INDEXER_PID_KI = 0;
  private final double INDEXER_PID_KD = 0.3;
  // Tried 0.1 and 0.3 for d value, 0.3 was best

  private final int INDEXER_MOTOR_CANBUS_ID = 20;
  private final boolean INDEXER_MOTOR_INVERTED = true;
  private final double INDEXER_GEAR_RATIO = 1.0;

  private final int INDEXER_NUMBER_OF_MOTORS = 1;

  private final double MOTOR_RAMP_RATE = 0.25;

  private final double INDEXER_SPEED = .6;

  private final AngularVelocity INDEXER_MAX_ANGULAR_VELOCITY = RPM.of(6500);
  private final AngularAcceleration INDEXER_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(6500);

  private final TalonFX m_indexerMotor = new TalonFX(INDEXER_MOTOR_CANBUS_ID);

  SmartMotorControllerConfig indexerMotorConfig =
      new SmartMotorControllerConfig(this)
          .withClosedLoopController(
              INDEXER_PID_KP,
              INDEXER_PID_KI,
              INDEXER_PID_KD,
              INDEXER_MAX_ANGULAR_VELOCITY,
              INDEXER_MAX_ANGULAR_ACCELERATION) // I-zone
          // .withTelemetry(SYSTEM_NAME, Robot.verbosity)
          .withIdleMode(MotorMode.COAST)
          .withStatorCurrentLimit(MOTOR_CURRENT_LIMIT)
          .withMotorInverted(INDEXER_MOTOR_INVERTED)
          .withClosedLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
          .withOpenLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(INDEXER_GEAR_RATIO)))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorController indexerMotorController =
      new TalonFXWrapper(
          m_indexerMotor, DCMotor.getKrakenX44(INDEXER_NUMBER_OF_MOTORS), indexerMotorConfig);

  private final FlyWheelConfig indexerMechanismConfig =
      new FlyWheelConfig(indexerMotorController).withDiameter(Inches.of(4)).withMass(Pounds.of(1));
  // .withTelemetry("IndexerMech",Robot.verbosity);

  private final FlyWheel indexerMechanism = new FlyWheel(indexerMechanismConfig);

  public IndexerSubsystem() {
    setName(SYSTEM_NAME);
  }

  public void setIndexerSpeed(double speed) {
    m_indexerMotor.set(speed);
  }

  public double getShooterSpeed() {
    return indexerMechanism.getSpeed().in(RPM);
  }

  public Command cmdSetIndexerSpeed(AngularVelocity rpm) {
    return indexerMechanism.setSpeed(rpm);
  }

  public Command cmdReverse() {
    return indexerMechanism.set(-INDEXER_SPEED);
  }

  public Command cmdIndex() {
    return indexerMechanism.set(INDEXER_SPEED);
  }

  public Command cmdStopIndex() {
    return indexerMechanism.set(0);
  }

  @Override
  public void simulationPeriodic() {
    indexerMechanism.simIterate();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("IndexVel ", indexerMechanism.getSpeed().in(RPM));
    if (Robot.limitSmart) {
      indexerMechanism.updateTelemetry();
    }
    SmartDashboard.putNumber(
        SYSTEM_NAME + ": Current(A)", m_indexerMotor.getStatorCurrent().getValueAsDouble());
  }
}
