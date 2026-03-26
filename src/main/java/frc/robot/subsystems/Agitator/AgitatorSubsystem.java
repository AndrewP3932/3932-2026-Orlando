package frc.robot.subsystems.Agitator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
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

public class AgitatorSubsystem extends SubsystemBase {

  private final String SYSTEM_NAME = "Agitator";

  private final double AGITATOR_PID_KP = 0.0;
  private final double AGITATOR_PID_KI = 0.0;
  private final double AGITATOR_PID_KD = 0.0;

  private final int AGITATOR_MOTOR_CANBUS_ID = 21;
  private final boolean AGITATOR_MOTOR_INVERTED = false;
  private final double AGITATOR_GEAR_RATIO = 1.0;

  private final double MOTOR_RAMP_RATE = 0.25;

  private final double MOTOR_CURRENT_LIMIT = 40;

  //Prev was .3
  private final double AGITATOR_SPEED = .45;

  private final int AGITATOR_NUMBER_OF_MOTORS = 1;

  private final AngularVelocity AGITATOR_MAX_ANGULAR_VELOCITY = RPM.of(500);
  private final AngularAcceleration AGITATOR_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(100);

  private final SparkFlex m_motor;
  private final FlyWheel m_agitatorMechanism;

  public AgitatorSubsystem() {
    m_motor = new SparkFlex(AGITATOR_MOTOR_CANBUS_ID, MotorType.kBrushless);

    SmartMotorControllerConfig agitatorMotorConfig =
        new SmartMotorControllerConfig(this)
            .withClosedLoopController(
                AGITATOR_PID_KP,
                AGITATOR_PID_KI,
                AGITATOR_PID_KD,
                AGITATOR_MAX_ANGULAR_VELOCITY,
                AGITATOR_MAX_ANGULAR_ACCELERATION) // I-zone
            // .withTelemetry("AgitatorMotor",Robot.verbosity)
            .withIdleMode(MotorMode.COAST)
            .withStatorCurrentLimit(Amps.of(MOTOR_CURRENT_LIMIT))
            .withMotorInverted(AGITATOR_MOTOR_INVERTED)
            .withClosedLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
            .withOpenLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
            .withGearing(
                new MechanismGearing(
                    GearBox.fromReductionStages(AGITATOR_GEAR_RATIO, AGITATOR_GEAR_RATIO)))
            .withControlMode(ControlMode.CLOSED_LOOP);

    SmartMotorController agitatorMotorController =
        new SparkWrapper(
            m_motor, DCMotor.getNeoVortex(AGITATOR_NUMBER_OF_MOTORS), agitatorMotorConfig);
    FlyWheelConfig agitatorMechanismConfig =
        new FlyWheelConfig(agitatorMotorController)
            .withDiameter(Inches.of(4))
            .withMass(Pounds.of(1));
    // .withTelemetry("AgitatorMech", Robot.verbosity);

    m_agitatorMechanism = new FlyWheel(agitatorMechanismConfig);

    setName(SYSTEM_NAME);
  }

  public void setAgitateSpeed(double speed) {
    m_motor.set(speed);
  }

  public Command cmdAgitate() {
    return m_agitatorMechanism.set(AGITATOR_SPEED);
  }

  public Command cmdStopAgitate() {
    return m_agitatorMechanism.set(0);
  }

  @Override
  public void periodic() {
    if (Robot.limitSmart) {
      m_agitatorMechanism.updateTelemetry();
    }
    SmartDashboard.putNumber(SYSTEM_NAME + ": Current(A)", m_motor.getOutputCurrent());
  }

  @Override
  public void simulationPeriodic() {
    m_agitatorMechanism.simIterate();
  }
}
