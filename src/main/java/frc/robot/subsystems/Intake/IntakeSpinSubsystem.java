package frc.robot.subsystems.Intake;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.Constants.RobotConstants.MOTOR_CURRENT_LIMIT;
// import static frc.robot.utilities.Util.logf;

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

public class IntakeSpinSubsystem extends SubsystemBase {
  private final String SYSTEM_NAME = "Intake-Spin";

  private final double INTAKE_SPEED = -.8;
  private final double EJECT_SPEED = .3;

  private final double SPIN_PID_KP = 0;
  private final double SPIN_PID_KI = 0;
  private final double SPIN_PID_KD = 0;

  private final double SPIN_GEAR_RATIO = 4.0;

  private final int SPIN_MOTOR_CANBUS_ID = 31;

  private final boolean SPIN_MOTOR_INVERTED = true;

  private final int SPIN_NUMBER_OF_MOTORS = 1;

  private final double SPIN_MOTOR_RAMP_RATE = 0.25;

  private final AngularVelocity SPIN_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration SPIN_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(60);

  private final SparkFlex m_spinMotor;

  private final FlyWheel m_spinMechanism;

  public IntakeSpinSubsystem() {
    m_spinMotor = new SparkFlex(SPIN_MOTOR_CANBUS_ID, MotorType.kBrushless);

    SmartMotorControllerConfig spinMotorConfig =
        new SmartMotorControllerConfig(this)
            .withClosedLoopController(
                SPIN_PID_KP,
                SPIN_PID_KI,
                SPIN_PID_KD,
                SPIN_MAX_ANGULAR_VELOCITY,
                SPIN_MAX_ANGULAR_ACCELERATION) // I-zone
            // .withTelemetry("SpinIntakeMotor",Robot.verbosity)
            .withIdleMode(MotorMode.COAST)
            .withMotorInverted(SPIN_MOTOR_INVERTED)
            .withStatorCurrentLimit(MOTOR_CURRENT_LIMIT)
            .withClosedLoopRampRate(Seconds.of(SPIN_MOTOR_RAMP_RATE))
            .withOpenLoopRampRate(Seconds.of(SPIN_MOTOR_RAMP_RATE))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(SPIN_GEAR_RATIO)))
            .withControlMode(ControlMode.CLOSED_LOOP);

    SmartMotorController spinMotorController =
        new SparkWrapper(m_spinMotor, DCMotor.getNeoVortex(SPIN_NUMBER_OF_MOTORS), spinMotorConfig);

    FlyWheelConfig spinMechanismConfig =
        new FlyWheelConfig(spinMotorController).withMass(Pounds.of(2)).withDiameter(Inches.of(1.5));
    // .withTelemetry("IntakeSpinMech",Robot.verbosity);

    m_spinMechanism = new FlyWheel(spinMechanismConfig);

    setName(SYSTEM_NAME);
  }

  public void flushHopper() {
    m_spinMotor.set(-0.6);
  }

  public Command flushHopperCommand() {
    return run(() -> flushHopper());
  }

  public void restoreIntakeAfterFlush() {
    m_spinMotor.set(0);
  }

  public Command restoreIntakeAfterFlushCommand() {
    return run(() -> restoreIntakeAfterFlush());
  }

  public Command cmdSpinIn() {
    return m_spinMechanism.set(INTAKE_SPEED);
  }

  public Command cmdSpinOut() {
    return m_spinMechanism.set(EJECT_SPEED);
  }

  public Command cmdStopSpin() {
    return m_spinMechanism.set(0);
  }

  public void simulationPeriodic() {
    m_spinMechanism.simIterate();
  }

  @Override
  public void periodic() {
    if (Robot.limitSmart) {
      m_spinMechanism.updateTelemetry();
    }
    SmartDashboard.putNumber(SYSTEM_NAME + ": Spin Current(A)", m_spinMotor.getOutputCurrent());
  }
}
