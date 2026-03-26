// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.utilities.Elastic;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  // private Command m_autonomousCommand;
  public static long count = 0;
  private static Alliance alliance;
  public static boolean shootAutomation = false;
  public static boolean gotAlliance = false;
  private final RobotContainer m_robotContainer;
  public static final boolean limitSmart = false;
  public static final TelemetryVerbosity verbosity = TelemetryVerbosity.LOW;

  public Robot() {
    m_robotContainer = new RobotContainer();
    m_robotContainer.configureAutoChooser();
    setAlliance();
  }

  // this will run and just log the exception for the entire match in about 3 of the 15 matches according to the head mentor
  public static void setAlliance() {
    // alliance = Alliance.Blue; 
    try {
      alliance = DriverStation.getAlliance().orElseThrow();
      gotAlliance = true;
      logf("Got alliance it is:%s", alliance.toString());
    } catch (Exception e) {
      alliance = Alliance.Blue;
      gotAlliance = false;
      logf("--------------  Error -- No alliance recieved. will default to:%s", alliance);
    }
  }

  public static long getCount() {
    return count;
  }

  public static boolean isAllianceBlue() {
    return alliance == Alliance.Blue;
  }

  @Override
  public void robotPeriodic() {
    count++;
    if (gotAlliance == false && count % 20 == 0) {
      setAlliance();
    }
     CommandScheduler.getInstance().run();
    if (count % 25 == 0) {
    m_robotContainer.setLimitSwitches();
    }
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
    m_robotContainer.setVisionThrotle(200);
  }

  @Override
  public void disabledPeriodic() {}

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    m_robotContainer.setVisionThrotle(0);
    m_robotContainer.homeAll().schedule();
    // m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    // if (m_autonomousCommand != null) {
    // CommandScheduler.getInstance().schedule(m_autonomousCommand);
    // }
    Elastic.selectTab("Autonomous");
    logf("++++++++++++++++++++++++++++++++ Auto selected: %s", m_robotContainer.m_autonomousChooser.getSelected().getName());
    CommandScheduler.getInstance().schedule(m_robotContainer.m_autonomousChooser.getSelected());
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    m_robotContainer.setVisionThrotle(0);
    m_robotContainer.m_turret.turretHome();
    m_robotContainer.m_climber.climbHomeAlt();
    Elastic.selectTab("Teleoperated");
  }

  @Override
  public void teleopPeriodic() {
    //logGCollections();
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }
}