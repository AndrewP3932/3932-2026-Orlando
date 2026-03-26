package frc.robot.subsystems.Shooter.components;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.RobotConstants.MOTOR_CURRENT_LIMIT;
import static frc.robot.utilities.Util.logf;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.utilities.Util;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.remote.TalonFXWrapper;

public class TurretSubsystem extends SubsystemBase {

  private final String SYSTEM_NAME = "TurretShooter";

  private final int TURRET_CANBUS_ID = 22;

  private final double TURRET_GEAR_RATIO = 14.4;

  private final double TURRET_PID_KP = 50;
  private final double TURRET_PID_KI = 9;
  private final double TURRET_PID_KD = 0;
  private final double HOMING_SPEED = .05;

  private final int TURRET_NUMBER_OF_MOTORS = 1;
  private final DigitalInput fwdLimitSwitch = new DigitalInput(0);
  private final DigitalInput revLimitSwitch = new DigitalInput(2);

  private final boolean TURRET_MOTOR_INVERTED = false;

  private final Angle OFFSET_TO_CENTER = Degrees.of(81.5);
  private double lastAngle = 0;
  private double closedLoopError;

  private enum State {
    IDLE,
    HOMING,
    MOVE_TO_CENTER,
    HOMED
  };

  private State state = State.IDLE;
  private State lastState = State.IDLE;

  private final AngularVelocity TURRET_MAX_ANGULAR_VELOCITY = RPM.of(500);
  private final AngularAcceleration TURRET_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(500);

  private final TalonFX m_turretMotor;

  private final Arm m_turretMechanism;
  private RobotContainer m_robotContainer;
  SmartMotorController smartTurretMotor;

  private boolean isHomed = false;
  private int simCount = 0;

  public TurretSubsystem(RobotContainer robotContainer) {
    m_robotContainer = robotContainer;
    m_turretMotor = new TalonFX(TURRET_CANBUS_ID);

    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withClosedLoopController(
                TURRET_PID_KP,
                TURRET_PID_KI,
                TURRET_PID_KD,
                TURRET_MAX_ANGULAR_VELOCITY,
                TURRET_MAX_ANGULAR_ACCELERATION)
            .withSoftLimit(Degrees.of(-220), Degrees.of(100))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(TURRET_GEAR_RATIO)))
            .withIdleMode(MotorMode.BRAKE)
            .withStatorCurrentLimit(MOTOR_CURRENT_LIMIT)
            .withMotorInverted(TURRET_MOTOR_INVERTED)
            .withControlMode(ControlMode.CLOSED_LOOP);

    smartTurretMotor =
        new TalonFXWrapper(
            m_turretMotor, DCMotor.getFalcon500(TURRET_NUMBER_OF_MOTORS), motorConfig);

    ArmConfig turretMechanismConfig =
        new ArmConfig(smartTurretMotor)
            .withLength(Meters.of(0.135))
            .withHardLimit(Degrees.of(-230), Degrees.of(110))
            .withMass(Pounds.of(1))
            .withStartingPosition(Degrees.of(0));

    m_turretMechanism = new Arm(turretMechanismConfig);
    setName(SYSTEM_NAME);
  }

  @Override
  public void simulationPeriodic() {
    m_turretMechanism.simIterate();
  }

  @Override
  public void periodic() {
    if (state != lastState) {
      logf("Turret state:%s", state);
      lastState = state;
    }
    double angle = m_turretMechanism.getAngle().in(Degrees);
    SmartDashboard.putNumber("Actual Angle", angle);
    closedLoopError = m_turretMotor.getClosedLoopError().getValueAsDouble() * 360;
    if (Robot.count % 10 == 2) {
      SmartDashboard.putString("TurState", state.toString());
      SmartDashboard.putBoolean("TurAtAngle", isTurretAtAngle());
      SmartDashboard.putNumber("TurPos", angle);
      SmartDashboard.putBoolean("Turret Homed", isHomed);
      if (Robot.limitSmart) {
        m_turretMechanism.updateTelemetry();
        SmartDashboard.putBoolean(SYSTEM_NAME + ": Forward Limit", !fwdLimitSwitch.get());
        SmartDashboard.putBoolean(SYSTEM_NAME + ": Reverse Limit", getReverseLimit());
       
        SmartDashboard.putNumber(SYSTEM_NAME + ": PID Rotation Err", closedLoopError);

        if (Math.abs(lastAngle - angle) > .05) {
          logf("Turret Angle: %.2f %s atAngle:%b", angle, state.toString(), isTurretAtAngle());
          lastAngle = angle;
        }
      }
    }
    switch (state) {
      case IDLE:
        break;
      case HOMING:
        isHomed = false;
        if(RobotBase.isSimulation()) {
          simCount++;
          if(simCount >= 50) {
          state = State.HOMED;
          simCount = 0;
          }
          break;
        }
        if (getForwardLimit()) {
          logf("Turret limit hit will move to center");
          m_turretMechanism.getMotor().setEncoderPosition(OFFSET_TO_CENTER);
          cmdStopTurret().schedule();
          // cmdSetAngle(OFFSET_TO_CENTER).schedule();
          state = State.MOVE_TO_CENTER;
        }
        break;
      case MOVE_TO_CENTER:
        cmdSetAngle(Degrees.of(0)).schedule();
        logf("MOVING TO CENTER HAS BEEN CALLED");
        state = State.HOMED;
      case HOMED:
        isHomed = true;
        state = State.IDLE;
        break;
    }
    SmartDashboard.putNumber(
        SYSTEM_NAME + ": Current(A)", m_turretMotor.getStatorCurrent().getValueAsDouble());
  }

  public Command cmdSet(double dutycycle) {
    return m_turretMechanism.set(dutycycle);
  }

  public void setAngle(Angle angle) {
    boolean angleOK = m_robotContainer.m_positioner.angleOK(angle.abs(Degrees));
    if (angleOK) {
      cmdSetAngle(angle).schedule();
    } else {
      if(Robot.count % 50 == 7) {
        logf("Turret setAngle Invalid:%.2f", angle.abs(Degrees));
      }
    }
  }

  private Command cmdSetAngle(Angle angle) {
    return m_turretMechanism.setAngle(angle);
  }

  public Command cmdStopTurret() {
    return m_turretMechanism.set(0);
  }

  public boolean getForwardLimit() {
    return !fwdLimitSwitch.get();
  }

  public boolean getReverseLimitDIO() {
    return !revLimitSwitch.get();
  }

  public boolean getReverseLimit() {
    return m_turretMotor.getReverseLimit().getValueAsDouble() == 0;
  }

  public Command cmdSysId() {
    return m_turretMechanism.sysId(Volts.of(3), Volts.of(3).per(Second), Second.of(30));
  }

  public boolean isTurretAtAngle() {
    return Math.abs(closedLoopError) < 1.0;
  }

  public double getAngle() {
    return m_turretMechanism.getAngle().in(Degrees);
  }

  public boolean isTurretHomed(){
    return isHomed;
  }

  public void turretHome() {
    if (state == State.IDLE) {
    Util.logf("Home Turret Started");
    m_turretMotor.set(HOMING_SPEED);
    state = State.HOMING;
    }
  }

  public void stopPID() {
    smartTurretMotor.stopClosedLoopController();
  }

  public Command turretHomeCommand() {
    return run(() -> turretHome()).until(() -> isTurretHomed());
  }
}
