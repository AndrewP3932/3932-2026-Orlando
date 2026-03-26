package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.utilities.Util.logf;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.Agitator.AgitatorSubsystem;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.subsystems.Indexer.IndexerSubsystem;
import frc.robot.subsystems.Shooter.PositionSubsystem;
import frc.robot.subsystems.Shooter.components.FlapSubsystem;
import frc.robot.subsystems.Shooter.components.FlywheelSubsystem;
import frc.robot.subsystems.Shooter.components.TurretSubsystem;

public class PositionAndShootCommand extends Command {
  private final FlywheelSubsystem flywheel;
  private final TurretSubsystem turret;
  private final PositionSubsystem shootData;
  private final FlapSubsystem flap;
  private final AgitatorSubsystem agitator;
  private final IndexerSubsystem indexer;
  private AngularVelocity rpm;
  private Angle turretAngle;

  public PositionAndShootCommand(
      FlywheelSubsystem flywheel,
      TurretSubsystem turret,
      FlapSubsystem m_flap,
      PositionSubsystem m_positioner,
      AgitatorSubsystem m_agitator,
      IndexerSubsystem m_index,
      SwerveSubsystem m_swerve) {

    // Use addRequirements() here to declare subsystem dependencies.

    this.flywheel = flywheel;
    this.turret = turret;
    this.flap = m_flap;
    this.shootData = m_positioner;
    this.agitator = m_agitator;
    this.indexer = m_index;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    logf("Start Shoot Command");
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (!Robot.shootAutomation) {
      turretAngle = Degrees.of(shootData.getTargetAngle());
      //
      rpm = RPM.of(-500);
      // turret.cmdSetAngle(Degrees.of(0)).schedule();
      // Enable shoot speed adjustment
      rpm = shootData.getShooterSpeed();
      flywheel.cmdSetShooterSpeed(rpm).schedule();
      // flap.setFlapLevel();
      double flapLevel = shootData.getFlapLevel();
      flap.setFlapLevel(flapLevel);
      turret.setAngle(turretAngle);

      boolean atSpeed = flywheel.isShooterAtSpeed(rpm);
      Boolean atAngle = turret.isTurretAtAngle();
      if (shootData.isShootValid()) {
        if (Robot.count % 50 == 5) {
          logf(
              "Shooter-na req:%.2f act:%.2f ok:%b turret req:%.2f act:%.2f ok:%b flap:%.2f",
              rpm.in(RPM),
              flywheel.getShooterSpeed(),
              atSpeed,
              turretAngle.in(Degrees),
              turret.getAngle(),
              atAngle,
              flapLevel);
        }
      }
      if (atSpeed) {
        // indexer.cmdIndex().schedule();
        indexer.cmdSetIndexerSpeed(RPM.of(4000)).schedule();
        agitator.cmdAgitate().schedule();
      }
      return;
    }
    rpm = shootData.getShooterSpeed();
    turretAngle = Degrees.of(shootData.getTargetAngle());
    boolean atSpeed = flywheel.isShooterAtSpeed(rpm);
    Boolean atAngle = turret.isTurretAtAngle();
    double flapLevel = shootData.getFlapLevel();
    if (shootData.isShootValid()) {
      if (Robot.count % 10 == 5) {
        logf(
            "Shooter-au req:%.2f act:%.2f ok:%b turret req:%.2f act:%.2f ok:%b flap:%.2f",
            rpm.in(RPM),
            flywheel.getShooterSpeed(),
            atSpeed,
            turretAngle.in(Degrees),
            turret.getAngle(),
            atAngle,
            flapLevel);
      }
      turret.setAngle(turretAngle);
      flywheel.cmdSetShooterSpeed(rpm).schedule();
      flap.setFlapLevel(flapLevel);
      if (atSpeed && atAngle) {
        // indexer.cmdIndex().schedule();
        indexer.cmdSetIndexerSpeed(RPM.of(4000)).schedule();
        agitator.cmdAgitate().schedule();
      }
    } else if (shootData.isInTransitionZone()) {
      flap.lowerFlap();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    logf("Shoot Complete stop all motors interruped:%b", interrupted);
    turret.cmdStopTurret().schedule();
    // flywheel.cmdDisableShooter().schedule();
    flywheel.cmdSetShooterSpeed(RPM.of(-500)).schedule();
    indexer.cmdStopIndex().schedule();
    agitator.cmdStopAgitate().schedule();
    flap.lowerFlap();
  }
}
