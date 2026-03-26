package frc.robot.subsystems.Climber;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.utilities.Util.logf;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ElevatorConfig;
import yams.mechanisms.positional.Elevator;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.remote.TalonFXWrapper;

public class ClimberSubsystem extends SubsystemBase {

  @SuppressWarnings("unused")
  private final String SYSTEM_NAME = "Climber";

  private final double CLIMBER_PID_KP = 30.0;
  private final double CLIMBER_PID_KI = 0.0;
  private final double CLIMBER_PID_KD = 0.0;

  private final int CLIMBER_MOTOR_CANBUS_ID = 34;
  private final boolean CLIMBER_MOTOR_INVERTED = false;
  private final double CLIMBER_GEAR_RATIO = 45;

  private final int CLIMBER_NUMBER_OF_MOTORS = 1;
  private final double CLIMBER_HOMING_SPEED = -.5;
  //private final double CLIMBER_CLIMB_SPEED = -0.3; // Need to add climb speed to climb logic
  private final double CLIMBER_MAGIC_NUMBER = 1.5; //6.7*2.5; // =D we're being serious
  private final double WANTED_EXTENSION_HEIGHT = 9.75; //Prev was 9
  private final double WANTED_CLIMBER_HEIGHT = 2;
  private final double EXTENSION_HEIGHT = WANTED_EXTENSION_HEIGHT * CLIMBER_MAGIC_NUMBER;
  private final double CLIMBER_HEIGHT = WANTED_CLIMBER_HEIGHT * CLIMBER_MAGIC_NUMBER;

  private final double MOTOR_RAMP_RATE = 0.5;

  private final AngularVelocity CLIMBER_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration CLIMBER_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(1000);
  private final DigitalInput limitSwitch = new DigitalInput(1);
  private final TalonFX climberMotor = new TalonFX(CLIMBER_MOTOR_CANBUS_ID);
  private final Angle CLIMBER_POS_HOMED = Degrees.of(0);
  private final Current CLIMER_CLIMB_CURRENT = Amps.of(60);

  private enum State {
    IDLE,
    HOMING,
    HOMED,
    CLIMBING,
  };

  private State state = State.IDLE;

  private boolean isHomed = false;
  private int simCount = 0;

  private final SmartMotorControllerConfig climberMotorConfig =
      new SmartMotorControllerConfig(this)
          .withClosedLoopController(
              CLIMBER_PID_KD,
              CLIMBER_PID_KI,
              CLIMBER_PID_KP,
              CLIMBER_MAX_ANGULAR_VELOCITY,
              CLIMBER_MAX_ANGULAR_ACCELERATION) // I-zone
          // .withTelemetry(SYSTEM_NAME, Robot.verbosity)
          .withMechanismCircumference(Inches.of(3.54))
          .withIdleMode(MotorMode.BRAKE)
          .withStatorCurrentLimit(CLIMER_CLIMB_CURRENT)
          .withMotorInverted(CLIMBER_MOTOR_INVERTED)
          .withClosedLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
          .withOpenLoopRampRate(Seconds.of(MOTOR_RAMP_RATE))
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(CLIMBER_GEAR_RATIO)))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorController climberMotorController =
      new TalonFXWrapper(
          climberMotor, DCMotor.getKrakenX60(CLIMBER_NUMBER_OF_MOTORS), climberMotorConfig);

  // private final ElevatorConfig climberMechanismConfig =
  //     new ElevatorConfig(climberMotorController)
  //         .withDrumRadius(Inches.of(.563))
  //         .withCascadingElevatorStages(1)
  //         .withMass(Pounds.of(5))
  //         .withTelemetry("ClimberMech", TelemetryVerbosity.HIGH)
  //         .withHardLimits(Inches.of(0), Inches.of(15))
  //         .withStartingHeight(Inches.of(0));

  private ElevatorConfig climberMechanismConfig =
      new ElevatorConfig(climberMotorController)
          .withStartingHeight(Inches.of(0))
          .withHardLimits(Inches.of(0), Inches.of(10))
          // .withTelemetry("Elevator", Robot.verbosity)
          .withMass(Pounds.of(5));

  private final Elevator climberMechanism = new Elevator(climberMechanismConfig);

  public void climbHomeAlt() {
    if (state == State.IDLE){
    logf("Home CLimber");
    climberMotor.set(CLIMBER_HOMING_SPEED);
    state = State.HOMING;
    }
  }

  public void climb() {
    if (climberHomed()) {
      state = State.IDLE;
      logf("Climber Deploy to inches:%.2f", CLIMBER_HEIGHT);
      climberMechanism.setHeight(Inches.of(CLIMBER_HEIGHT)).schedule();
    } else {
      logf("Climber not homed -- deploy will not be executed");
    }
  }

  public void climberDeploy() {
    if (climberHomed()) {
      state = State.IDLE;
      logf("Climber Deploy to inches:%.2f", EXTENSION_HEIGHT);
      climberMechanism.setHeight(Inches.of(EXTENSION_HEIGHT)).schedule();
    } else {
      logf("Climber not homed -- deploy will not be executed");
    }
  }

  public void deltaClimb() {
    if (climberHomed()) {
      //double pos = climberMotor.getPosition().getValueAsDouble();
      double pos = climberMechanism.getHeight().abs(Meters);
      logf("Delta CLimb position:%.2f", pos );
      // TODO need some code here
    } else {
      logf("Climber Not homed - no delta climb");
    }
  }

  public Command cmdSet(double set) {
    return climberMechanism.set(set);
  }

  public Command homeClimber() {
    return run(() -> climbHomeAlt()).until(() -> climberHomed());
  }

  @Override
  public void simulationPeriodic() {
    climberMechanism.simIterate();
  }

  public boolean climberHomed() {
    return isHomed;
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Climber Homed", isHomed);
    switch (state) {
      case IDLE:
        break;
      case HOMING:
        isHomed = false;
        if(RobotBase.isSimulation()) {
          simCount++;
          if (simCount >= 50)
          {
            state = State.HOMED;
            simCount = 0;
          }
          break;
        }
        if (getReverseLimitSwitch()) {
          state = State.HOMED;
          climberMechanism.set(.01).schedule();
          logf("Climber has been homed");
          climberMechanism.getMotor().setEncoderPosition(CLIMBER_POS_HOMED);
        }
        break;
      case HOMED:
        isHomed = true;
        state = State.IDLE;
        break;
      case CLIMBING:
        if (getReverseLimitSwitch()) {
          state = State.HOMED;
          climberMechanism.set(.01).schedule();
          logf("Climber climb complete");
          climberMechanism.getMotor().setEncoderPosition(CLIMBER_POS_HOMED);
        }
        break;
    }
    if (Robot.count % 20 == 3) {
      if (Robot.limitSmart) {
        climberMechanism.updateTelemetry();
        SmartDashboard.putNumber("ClmbMechPos", climberMechanism.getHeight().in(Meters));
        SmartDashboard.putNumber("ClmbVel", climberMotor.getRotorVelocity().getValueAsDouble());
      }
      SmartDashboard.putNumber("ClmbPos", climberMotor.getPosition().getValueAsDouble());
      SmartDashboard.putNumber("ClmbMechPos", climberMechanism.getHeight().in(Inches));
      SmartDashboard.putNumber("ClmbCurrent", climberMotor.getStatorCurrent().getValueAsDouble());
      SmartDashboard.putBoolean("ClmbLimitSwitch", getReverseLimitSwitch());
      SmartDashboard.putString("ClmbState", state.toString());
    }
  }

  public boolean getReverseLimitSwitch() {
    return !limitSwitch.get();
  }
}
