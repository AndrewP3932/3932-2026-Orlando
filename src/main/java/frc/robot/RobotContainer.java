// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.utilities.Util.logf;

import java.io.File;
import java.util.function.DoubleSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.MyDriveToPose;
import frc.robot.commands.PositionAndShootCommand;
import frc.robot.subsystems.Agitator.AgitatorSubsystem;
import frc.robot.subsystems.Climber.ClimberSubsystem;
import frc.robot.subsystems.Drive.DriveConstants;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.subsystems.Indexer.IndexerSubsystem;
import frc.robot.subsystems.Indicator.IndicatorSubsystem;
import frc.robot.subsystems.Intake.IntakeSpinSubsystem;
import frc.robot.subsystems.Intake.IntakeTiltSubsystem;
import frc.robot.subsystems.Shooter.PositionSubsystem;
import frc.robot.subsystems.Shooter.components.FlapSubsystem;
import frc.robot.subsystems.Shooter.components.FlywheelSubsystem;
import frc.robot.subsystems.Shooter.components.TurretSubsystem;
import frc.robot.subsystems.Vision.VisionSubsystem;
import frc.robot.utilities.ChassisSwitcher;
import swervelib.SwerveInputStream;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class RobotContainer {
  private final SwerveSubsystem m_drivebase;
  public final ClimberSubsystem m_climber;
  private final FlywheelSubsystem m_flywheel;
  private final FlapSubsystem m_flap;
  public final TurretSubsystem m_turret;
  private final IntakeTiltSubsystem m_intakeTilt;
  private final IntakeSpinSubsystem m_intakeSpin;

  private VisionSubsystem m_visionRear;
  private VisionSubsystem m_visionRight;
  private final IndexerSubsystem m_indexer;
  private final AgitatorSubsystem m_agitator;
  public final PositionSubsystem m_positioner;
  public final SendableChooser<Command> m_autonomousChooser;
  private final CommandXboxController m_driverController;
  private final CommandXboxController m_operatorController;
  private final CommandXboxController m_operatorTestController;
  private final SwerveInputStream m_driveAngularVelocity;
  private final IndicatorSubsystem m_indicatorSubsystem;

  @SuppressWarnings("unused")
  private final SwerveInputStream m_driveDirectAngle;

  private Command m_driveFieldOrienteCommand;

  public RobotContainer() {
    // Setup chassis-specific configuration
    File swerveConfig;
    switch (ChassisSwitcher.getChassisType()) {
      case DefenseBot2025:
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.LOW;
        swerveConfig = new File(Filesystem.getDeployDirectory(), "swerveconfig_defense2025");
        break;
      case Competition2026:
      default:
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.POSE;
        swerveConfig = new File(Filesystem.getDeployDirectory(), "swerveconfig_comp2026");
        break;
    }

    m_drivebase = new SwerveSubsystem(swerveConfig);
    m_visionRight = new VisionSubsystem(m_drivebase, "limelight-right", "Right");
    m_visionRear = new VisionSubsystem(m_drivebase, "limelight-rear", "Rear");
    m_indicatorSubsystem = new IndicatorSubsystem(this);
    m_turret = new TurretSubsystem(this);
    m_positioner = new PositionSubsystem(m_drivebase, m_indicatorSubsystem, this);
    m_flywheel = new FlywheelSubsystem();
    m_climber = new ClimberSubsystem();
    m_flap = new FlapSubsystem();

    m_intakeTilt = new IntakeTiltSubsystem();
    m_intakeSpin = new IntakeSpinSubsystem();
    // new PowerHub(false);
    m_indexer = new IndexerSubsystem();
    m_agitator = new AgitatorSubsystem();

    registerNamedCommands();

    m_autonomousChooser = AutoBuilder.buildAutoChooser();
    m_driverController = new CommandXboxController(OperatorConstants.kDriverControllerPort);
    m_operatorController = new CommandXboxController(OperatorConstants.kOperatorControllerPort);
    m_operatorTestController =
        new CommandXboxController(OperatorConstants.kOperatorTestControllerPort);

    m_driveAngularVelocity =
        SwerveInputStream.of(
                m_drivebase.getSwerveDrive(),
                () -> m_driverController.getLeftY() * -1,
                () -> m_driverController.getLeftX() * -1)
            .withControllerRotationAxis(getDriveXInverted())
            .deadband(DriveConstants.DEADBAND)
            .scaleTranslation(2.0)
            .allianceRelativeControl(true);
    m_driveDirectAngle =
        m_driveAngularVelocity
            .copy()
            .withControllerHeadingAxis(m_driverController::getRightX, m_driverController::getRightY)
            .headingWhile(true);
    m_driveFieldOrienteCommand = m_drivebase.driveFieldOriented(m_driveAngularVelocity);

    configureAutoChooser();
    driverBindings();
    operatorBindingForCompetion(m_operatorController);
    operatorTestBindings(m_operatorTestController);
    m_drivebase.setDefaultCommand(m_driveFieldOrienteCommand);
  }

  public void setVisionThrotle(int throtle) {
    m_visionRear.setThrotle(throtle);
    m_visionRight.setThrotle(throtle);
  }

  public void configureAutoChooser() {
    // Put the chooser on the dashboard so it appears as a dropdown
    SmartDashboard.putData("Auto Chooser", m_autonomousChooser);
  }

  private Pose2d getInitPose() {
    if (Robot.isAllianceBlue()) {
      return new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(180));
    } else {
      return new Pose2d(new Translation2d(15.341, 1.2), Rotation2d.fromDegrees(0));
    }
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate
   */
  private void driverBindings() {
    m_driverController
        .start()
        .onTrue(
            Commands.runOnce(() -> m_drivebase.resetOdometry(getInitPose()))
                .andThen(myLogf("Reset Pose to 1.2,1.2,180")));

    m_driverController.back().onTrue(homeAll());

    //TODO: verify this does not break when on red alliance
    m_driverController
        .a()
        .onTrue((Commands.runOnce(m_drivebase::zeroGyro)).andThen(myLogf("Reset Gyro")));

    // Button y -- will printout a table that shows values for all distances
    //m_driverController.y().onTrue(new InstantCommand(() ->m_positioner.testMap()));

    //Button y -- get vision result from each of the cameras
    m_driverController.y().onTrue(new InstantCommand(() -> logf("Vision Poses %s %s", m_visionRight.getVisionResult(), m_visionRear.getVisionResult())));

    // Turret buttons on povs for testing purposes because buttons ran out on operator controller
    m_driverController
        .povUp()
        .whileTrue(new InstantCommand(() -> m_turret.setAngle(Degrees.of(0))));
    m_driverController
        .povRight()
        .whileTrue(new InstantCommand(() -> m_turret.setAngle(Degrees.of(-45))));
    m_driverController
        .povLeft()
        .whileTrue(new InstantCommand(() -> m_turret.setAngle(Degrees.of(45))));
    m_driverController
        .povUp()
        .whileTrue(new InstantCommand(() -> m_turret.setAngle(Degrees.of(0))));
    // m_driverController.povDown().onTrue(new InstantCommand(() -> m_turret.turretHome()));
    m_driverController.povDown().onTrue(m_turret.turretHomeCommand()); 

    m_driverController.rightTrigger().whileTrue(m_intakeSpin.cmdSpinIn());
    m_driverController.rightTrigger().whileFalse(m_intakeSpin.cmdStopSpin());

    m_driverController
        .leftTrigger()
        .whileTrue(
            new PositionAndShootCommand(
                m_flywheel, m_turret, m_flap, m_positioner, m_agitator, m_indexer, m_drivebase));
  }

  /*
    # Operator Box Buttons for:
  - Intake Tilt In  - Hit Button 1
  - Intake Tilt Out - Hit Button 2
  - Intake Spinner On - Hit Button 3
  - Intake Spinner Off - Hit Button 4
  - Climber Deploy - Hold Button 5
  - Climber Climb - Hit Button 6
  - Climber Down - Retract or Home - Hit Button 7
  - Shoot - Turns on shooter waits, then turns on indexer and agitator - Hold Button 9
  - Override shot from neutral zone, i.e. shoot to alternative point - Hold Button 10
  - Reverse Indexer -- clear balls out of indexer -- Hold Button 11
  - Spinner Out -- Set the spin to eject ball out - Hold Button 13
  - Turn Off Shooter - Press Button 14
  - Center turret - Press Button 15
  - Flush Hopper - Hold Button 16 - POV Left

  - Button 13 0 < -.5
  - Button 14 0 > .5
  - Button 15 1 > .5
  - Button 16 1 < -.5
  */

  private void operatorBindingForCompetion(CommandXboxController controller) {
    // Buttons for intake
    controller
        .button(1)
        .whileTrue(
            new InstantCommand(() -> m_intakeTilt.setAngleTilt(m_intakeTilt.TILT_OUT_ANGLE)));
    controller
        .button(2)
        .whileTrue(new InstantCommand(() -> m_intakeTilt.setAngleTilt(m_intakeTilt.TILT_IN_ANGLE)));
    controller.button(3).whileTrue(m_intakeSpin.cmdSpinIn());
    controller.button(4).whileTrue(m_intakeSpin.cmdStopSpin());

    // Buttons for Climber
    controller.button(5).whileTrue(new InstantCommand(() -> m_climber.climberDeploy()));
    controller.button(6).whileTrue(new InstantCommand(() -> m_climber.climb()));
    controller.button(7).onTrue(m_climber.homeClimber());
    // Buttons for shoot
    controller
        .button(9)
        .whileTrue(
            new PositionAndShootCommand(
                m_flywheel, m_turret, m_flap, m_positioner, m_agitator, m_indexer, m_drivebase));

    // Button 10 Shoot override - when in neutral zone
    controller
        .button(10)
        .whileTrue(m_positioner.targetOverride())
        .whileFalse(m_positioner.notOverrided());

    // Button 11 Reverse Indexer
    controller.button(11).whileTrue(m_indexer.cmdReverse()).whileFalse(m_indexer.cmdStopIndex());

    // Button 13 --  0 < -.5 Spin out
    controller
        .axisLessThan(0, -.5)
        .whileTrue(m_intakeSpin.cmdSpinOut())
        .onFalse(m_intakeSpin.cmdStopSpin());

    // Button 14 -- 0 > 5 Shut off shotter
    controller.axisGreaterThan(0, .5).whileTrue(m_flywheel.cmdDisableShooter());

    // Button 16 -- 1 < .5 Flush Hopper
    controller
        .axisLessThan(1, -.5)
        .whileTrue(m_intakeTilt.flushHopperCommand().alongWith(m_intakeSpin.flushHopperCommand()))
        .onFalse(
            m_intakeTilt
                .restoreIntakeAfterFlushCommand()
                .alongWith(m_intakeSpin.restoreIntakeAfterFlushCommand()));
  }

  /*
   * 1. Shooter Fast
   * 2. Shooter Medium
   * 3. Shooter Off
   * 4. Toggle Flap Low to High to Low
   * 5. Intake Spin In
   * 6. Intake Spin Out
   * 7. Intake Spin Stop
   * 8. Intake Tilt Home
   * 9. Intake Tilt Delta Out 10 degrees
   * 10. Intake Tilt Delta In 10 degrees
   * 11. Indexer On
   * 12. Indexer Off
   * 13. Climb Extend
   * 14. Home Climber
   * 15. Shoot
   * 16. Lower Flap
   */

  private void operatorTestBindings(CommandXboxController controller) {

    // Buttons for shooter
    // controller.button(1).onTrue(m_flywheel.cmdSetShooterSpeed(RPM.of(-2000)));
    controller.button(1).whileTrue(Commands.runOnce(() -> m_flap.setFlapLevel(.5)));
    controller.button(2).onTrue(m_flywheel.cmdSetShooterSpeed(RPM.of(-500)));
    controller.button(3).onTrue(m_flywheel.cmdDisableShooter());
    controller.button(4).onTrue(new InstantCommand(() -> m_flap.toggleFlap()));

    // Buttons for intake
    controller.button(5).whileTrue(m_intakeSpin.cmdSpinIn());
    controller.button(6).whileTrue(m_intakeSpin.cmdSpinOut());
    controller.button(7).onTrue(m_intakeSpin.cmdStopSpin());
    controller.button(8).onTrue(new InstantCommand(() -> m_intakeTilt.intakeHome()));

    // Delta buttons for intake tilt
    controller
        .button(9)
        .whileTrue(new InstantCommand(() -> m_intakeTilt.setDeltaAngleTilt(Degrees.of(10))));
    controller
        .button(10)
        .whileTrue(new InstantCommand(() -> m_intakeTilt.setDeltaAngleTilt(Degrees.of(-10))));

    // Buttons 11, 12  for indexer
    controller.button(11).whileTrue(m_indexer.cmdIndex());
    controller.button(12).whileTrue(m_indexer.cmdStopIndex());

    // Button 13 -- Climb
    controller.axisLessThan(1, -.5).whileTrue(new InstantCommand(() -> m_climber.deltaClimb()));

    // Button 14 -- Home CLimber
    controller.axisGreaterThan(1, .5).onTrue(new InstantCommand(() -> m_climber.climbHomeAlt()));

    // Button 15 -- Shoot based upon angle
    controller
        .axisGreaterThan(0, .5)
        .whileTrue(
            new PositionAndShootCommand(
                m_flywheel, m_turret, m_flap, m_positioner, m_agitator, m_indexer, m_drivebase));
    // controller.axisLessThan(0, -.5).onTrue(new InstantCommand(() ->
    // m_autonomousChooser.getSelected().schedule()));

    // Button 16 -- lower flap -- will change to AutoChooser at some point
    // controller.axisLessThan(0, -.5).onTrue(new InstantCommand(() -> m_flap.lowerFlap()));
  }

  // Bindings to support driving tests
  void miscBindings() {
    m_driverController
        .povUp()
        .onTrue(
            m_drivebase
                .driveToPose(new Pose2d(new Translation2d(2.97, 4.025), Rotation2d.fromDegrees(0)))
                .andThen(new WaitCommand(2))
                .andThen(
                    m_drivebase
                        .driveToPose(
                            new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
                        .andThen(
                            new InstantCommand(() -> logf("Translation to 1.2,1.2 complete")))));
    m_driverController
        .povDown()
        .onTrue(
            new MyDriveToPose(
                m_drivebase, new Pose2d(new Translation2d(2.3, 3.8), Rotation2d.fromDegrees(180))));
    m_driverController
        .leftBumper()
        .whileTrue(
            myLogf("Turn to 45 degrees")
                .andThen(
                    m_drivebase
                        .driveToPose(
                            new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
                        .andThen(
                            new WaitCommand(3)
                                .andThen(
                                    m_drivebase.driveToPose(
                                        new Pose2d(
                                            new Translation2d(1.2, 1.2),
                                            Rotation2d.fromDegrees(0))))
                                .andThen(myLogf("Turn to 0 degrees"))))); // Run for
  }

  // /**
  //  * Use this to pass the autonomous command to the main {@link Robot} class.
  //  *
  //  * @return the command to run in autonomous
  //  * @throws org.json.simple.parser.ParseException
  //  * @throws FileVersionException
  //  */
  // public Command getAutonomousCommand(String path, boolean pathPlanner) {
  //   logf("Run path:%s planner:%b", path, pathPlanner);
  //   if (pathPlanner) {
  //     // Use for path from PathPlanner
  //     return m_drivebase.getAutonomousCommand(path);
  //   } else {
  //     // Use for Choreo path
  //     try {
  //       logf("Path:%s", path);
  //       PathPlannerPath choreoPath = PathPlannerPath.fromChoreoTrajectory(path);
  //       logf("Path for choreo:%s", choreoPath);
  //       Command cmd = AutoBuilder.followPath(choreoPath);
  //       cmd.addRequirements(m_drivebase);
  //       return cmd;
  //     } catch (Exception e) {
  //       e.printStackTrace();
  //       return Commands.print("Failed to load path");
  //     }
  //   }
  // }

  public Command getAutonomousCommand() {
    return m_autonomousChooser.getSelected();
  }

  public Command myLogf(String pattern, Object... args) {
    return new InstantCommand(() -> logf(pattern, args));
  }

  DoubleSupplier getDriveXInverted() {
    return () -> -m_driverController.getRightX();
  }

  public Command homeAll() {
    // m_turret, m_intakeTilt, m_climber
    return myLogf("Home All Starting")
        .alongWith(m_intakeTilt.homeIntakeCommand())
        .alongWith(m_climber.homeClimber())
        .alongWith(m_turret.turretHomeCommand())
        .andThen(myLogf("Home All Finished"));
  }



  public boolean[] getLimitSwitches() {
    boolean[] switches = {
      m_turret.getForwardLimit(),
      // m_turret.getReverseLimit(),
      // m_turret.getReverseLimitDIO(),
      m_intakeTilt.getForwardLimit(),
      // m_intakeTilt.getReverseLimit(),
      m_climber.getReverseLimitSwitch(),
    };
    return switches;
  }

  public void setLimitSwitches() {
    m_indicatorSubsystem.setLimitSwitches(getLimitSwitches());
  }

  public void registerNamedCommands(){
    NamedCommands.registerCommand("HomeAll", homeAll());//.alongWith(myLogf("Home All - Named")));

    NamedCommands.registerCommand(
        "IntakeOn", m_intakeSpin.cmdSpinIn()
        .alongWith(myLogf("Intake On"))
        .andThen(myLogf("Intake On End")));

    NamedCommands.registerCommand(
        "IntakeOut",
        new InstantCommand(() -> m_intakeTilt.setAngleTilt(m_intakeTilt.TILT_OUT_ANGLE))
        .alongWith(myLogf("Intake Out"))
        .andThen(myLogf("Intake Out End")));

    NamedCommands.registerCommand(
        "IntakeIn",
        new InstantCommand(() -> m_intakeTilt.setAngleTilt(m_intakeTilt.TILT_IN_ANGLE))
        .alongWith(myLogf("Intake IN - Named"))
        .andThen(myLogf("Intake In End")));

    // NamedCommands.registerCommand(
    //     "FlushHopper",
    //     m_intakeTilt
    //         .flushHopperCommand()
    //         .alongWith(m_intakeSpin.flushHopperCommand())
    //         .alongWith(myLogf("Flush Hopper - Named"))
    //         .andThen(myLogf("Flush Hopper End")));
    
    NamedCommands.registerCommand(
        "FlushHopper",
        new InstantCommand(() -> m_intakeTilt.flushHopper())
            .alongWith(new InstantCommand(() -> m_intakeSpin.flushHopper()))
            .alongWith(myLogf("Flush Hopper - Named"))
            .andThen(myLogf("Flush Hopper End")));

    NamedCommands.registerCommand(
        "FlushHopperEnd",
        new InstantCommand(() -> m_intakeTilt.restoreIntakeAfterFlush())
            .alongWith(new InstantCommand(() -> m_intakeSpin.restoreIntakeAfterFlush()))
            .alongWith(myLogf("Flush Hopper End Start"))
            .andThen(myLogf("Flush Hopper End End")));

    NamedCommands.registerCommand(
        "PositionToShoot",
            new PositionAndShootCommand(
                m_flywheel, m_turret, m_flap, m_positioner, m_agitator, m_indexer, m_drivebase)
            .andThen(myLogf("Prepare to Shoot"))
            .andThen(myLogf("Prepare to Shoot End")));
  }
}
