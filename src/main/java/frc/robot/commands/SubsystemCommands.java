package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Agitator.AgitatorSubsystem;
import frc.robot.subsystems.Indexer.IndexerSubsystem;
// import frc.robot.subsystems.Shooter.PositionSubsystem;
// import frc.robot.subsystems.Shooter.components.FlapSubsystem;
import frc.robot.subsystems.Shooter.components.FlywheelSubsystem;

// import frc.robot.subsystems.Shooter.components.TurretSubsystem;

public class SubsystemCommands {

  // public static Command startShooting(
  //     FlywheelSubsystem shooter,
  //     IndexerSubsystem indexer,
  //     AgitatorSubsystem agitator,
  //     TurretSubsystem turret,
  //     FlapSubsystem flap,
  //     PositionSubsystem shootData) {
  //   return Commands.sequence(
  //       new ShooterPositionCommand(shooter, turret, flap, shootData),
  //       indexer.cmdIndex().alongWith(agitator.cmdAgitate()));
  // }

  public static Command stopShooting(
      FlywheelSubsystem shooter, IndexerSubsystem indexer, AgitatorSubsystem agitator) {
    return Commands.parallel(
        shooter.cmdDisableShooter(), indexer.cmdStopIndex(), agitator.cmdStopAgitate());
  }
}
