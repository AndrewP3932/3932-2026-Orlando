package frc.robot.subsystems.Intake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.Constants.RobotConstants.MOTOR_CURRENT_LIMIT;
import static frc.robot.utilities.Util.logf;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.remote.TalonFXWrapper;

public class IntakeTiltSubsystem extends SubsystemBase {
  private final String SYSTEM_NAME = "IntakeTilt";
  private final double HOMING_SPEED_TILT = .1;

  private final double TILT_PID_KP = 20;
  private final double TILT_PID_KI = 0;
  private final double TILT_PID_KD = 0;

  private final double TILT_GEAR_RATIO = 45;

  private final int TILT_MOTOR_CANBUS_ID = 32;

  private final boolean TILT_MOTOR_INVERTED = false;

  private final int TILT_NUMBER_OF_MOTORS = 1;

  private final double TILT_MOTOR_RAMP_RATE = 0.25;

  private final AngularVelocity TILT_MAX_ANGULAR_VELOCITY = RPM.of(3000);
  private final AngularAcceleration TILT_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(3000);

  private final TalonFX m_tiltMotor;

  // private final Time BOUNCE_WAIT_TIME = Seconds.of(.3);
  public final Angle TILT_OUT_ANGLE = Degrees.of(-130);
  public final Angle TILT_FLUSH_ANGLE = Degrees.of(-40);
  public final Angle TILT_IN_ANGLE = Degrees.of(-0);

  public final Arm m_tiltMechanism;

  private final Angle INTAKE_POS_HOMED = Degrees.of(0);
  double lastAngle = 0;

  private enum State {
    IDLE,
    HOMING,
    HOMED
  };

  private State state = State.IDLE;

  private boolean isHomed = false;
  private int simCount = 0;

  public IntakeTiltSubsystem() {
    m_tiltMotor = new TalonFX(TILT_MOTOR_CANBUS_ID);

    SmartMotorControllerConfig talonTiltMotorConfig =
        new SmartMotorControllerConfig(this)
            .withClosedLoopController(
                TILT_PID_KP,
                TILT_PID_KI,
                TILT_PID_KD,
                TILT_MAX_ANGULAR_VELOCITY,
                TILT_MAX_ANGULAR_ACCELERATION) // I-zone
            .withIdleMode(MotorMode.BRAKE)
            .withMotorInverted(TILT_MOTOR_INVERTED)
            .withStatorCurrentLimit(MOTOR_CURRENT_LIMIT)
            .withClosedLoopRampRate(Seconds.of(TILT_MOTOR_RAMP_RATE))
            .withOpenLoopRampRate(Seconds.of(TILT_MOTOR_RAMP_RATE))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(TILT_GEAR_RATIO)))
            .withControlMode(ControlMode.CLOSED_LOOP);

    SmartMotorController tiltMotorController =
        new TalonFXWrapper(
            m_tiltMotor, DCMotor.getFalcon500(TILT_NUMBER_OF_MOTORS), talonTiltMotorConfig);

    ArmConfig tiltMechanismConfig =
        new ArmConfig(tiltMotorController)
            .withLength(Inches.of(14))
            .withHardLimit(Degrees.of(-360), Degrees.of(360))
            .withStartingPosition(Degrees.of(0))
            .withMass(Pounds.of(3));

    m_tiltMechanism = new Arm(tiltMechanismConfig);
    setName(SYSTEM_NAME);
  }

  public void intakeHome() {
    if(state == State.IDLE) {
      logf("Home Intake");
      m_tiltMotor.set(HOMING_SPEED_TILT);
      state = State.HOMING;
    }
  }

  private void pleaseHomeWarning() {
    logf("--------------------------------------------------------------");
    logf("Please Home the tilt before runing the command");
    logf("--------------------------------------------------------------");
  }

  public void setDeltaAngleTilt(Angle angle) {
    if (!isHomed) {
      pleaseHomeWarning();
      return;
    }
    double currentAngle = m_tiltMotor.getPosition().getValueAsDouble();
    lastAngle += angle.in(Degrees);
    logf(
        "Intake Tilt Delta angle:%.2f lastAngle:%.2f currentAngle:%.2f",
        angle.in(Degrees), lastAngle, currentAngle);
    m_tiltMechanism.setAngle(Degrees.of(lastAngle)).schedule();
  }

  public void setAngleTilt(Angle angle) {
    logf("Intake On function");
    if (!isHomed) {
      pleaseHomeWarning();
      return;
    }
    double currentAngle = m_tiltMotor.getPosition().getValueAsDouble();
    logf("Intake tilt angle:%.2f currentAngle:%.2f", angle.in(Degrees), currentAngle);
    m_tiltMechanism.setAngle(angle).schedule();
    lastAngle = angle.in(Degrees);
  }

  public boolean isIntakeHomed() {
    return isHomed;
  }

  public void flushHopper() {
    m_tiltMechanism.setAngle(TILT_FLUSH_ANGLE).schedule();
  }

  public Command flushHopperCommand() {
    return Commands.either(
        new InstantCommand(() -> flushHopper()),
        new InstantCommand(() -> pleaseHomeWarning()),
        () -> isHomed);
  }

  public void restoreIntakeAfterFlush() {
    m_tiltMechanism.setAngle(TILT_OUT_ANGLE).schedule();
  }

  public Command restoreIntakeAfterFlushCommand() {
    return run(() -> restoreIntakeAfterFlush());
  }

  // public Command cmdSetAngle(Angle angle) {
  //   return Commands.either(
  //       new InstantCommand(() -> m_tiltMechanism.setAngle(angle)),
  //       new InstantCommand(() -> pleaseHomeWarning()),
  //       () -> isHomed);
  // }

  public Command homeIntakeCommand() {
    return run(() -> intakeHome()).until(() -> isIntakeHomed());
  }

  public boolean getForwardLimit() {
    return m_tiltMotor.getForwardLimit().getValueAsDouble() == 0;
  }

  public boolean getReverseLimit() {
    return m_tiltMotor.getReverseLimit().getValueAsDouble() == 0;
  }

  @Override
  public void simulationPeriodic() {
    m_tiltMechanism.simIterate();
  }

  @Override
  public void periodic() {
    double current = m_tiltMotor.getStatorCurrent().getValueAsDouble();
    SmartDashboard.putNumber("TiltCur", current);
    SmartDashboard.putBoolean("Tilt Homed", isHomed);
    SmartDashboard.putString("Intake Tilt State",state.toString());
    if (Robot.count % 250 == 25 && current > .5) {
      logf(
          "Tilt Current:%.2f rLim:%b fLim:%b pos:%.2f state:%s",
          current,
          getReverseLimit(),
          getForwardLimit(),
          m_tiltMotor.getPosition().getValueAsDouble(),
          state);
    }
    switch (state) {
      case IDLE:
        break;
      case HOMING:
        isHomed = false;
        if(RobotBase.isSimulation()) {
          simCount++;
          if (simCount >= 50) {
          state = State.HOMED;
          simCount = 0;
          }
          break;
        }
        if (getForwardLimit()) {
          m_tiltMotor.set(0);
          logf("Intake tilt has been homed");
          m_tiltMechanism.getMotor().setEncoderPosition(INTAKE_POS_HOMED);
          state = State.HOMED;
          lastAngle = 0;
        }
        break;
      case HOMED:
        isHomed = true;
        state = State.IDLE;
        break;
    }
    if(Robot.limitSmart) {
      m_tiltMechanism.updateTelemetry();
      SmartDashboard.putBoolean("Tilt ForLim", getForwardLimit());
      SmartDashboard.putBoolean("Tilt RevLim", getReverseLimit());
      SmartDashboard.putNumber("Tilt Encoder", m_tiltMotor.getPosition().getValue().in(Degrees));
      SmartDashboard.putNumber("LastAngle:%.2f", lastAngle);
    }
    SmartDashboard.putNumber(
        SYSTEM_NAME + ": Tilt Current(A)", m_tiltMotor.getStatorCurrent().getValueAsDouble());
  }
}
