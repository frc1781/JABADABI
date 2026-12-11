// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import org.wpilib.net.WebServer;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Filesystem;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.util.Preferences;
import java.io.File;

public class Robot extends LoggedRobot {
  private Command autoRoutine;
  private RobotContainer theRobotContainer;
  private Timer disabledTimer;
  private static Robots thisRobot = Robots.NOBODY;
  private PowerDistribution pdh;

  public void robotInit() {
       if (!Preferences.containsKey("robot")) { 
      //uncomment below to give a robot a name, then make sure to comment back!
      //ONLY UNCOMMENT ONCE FOR A SPECIFIC ROBORIO
      // Preferences.setString("robot", "savitar"); 
    //  System.out.println("Recorded name of robot as myRobot");
      System.out.println("Robot has not been named in preferences");
    }
    else {
      String robotNameString = Preferences.getString("robot", "nobody");
      thisRobot = Robots.fromString(robotNameString);
      System.out.println("This robot is called " + thisRobot.asString());
    } 
    theRobotContainer = new RobotContainer();
    disabledTimer = new Timer(); //for turning off breaking when disabled

    if (isReal()) {
      Logger.addDataReceiver(new WPILOGWriter());
      Logger.addDataReceiver(new NT4Publisher());
      pdh = new PowerDistribution(1, PowerDistribution.ModuleType.kRev);
      pdh.setSwitchableChannel(true);
    } else {
      Logger.addDataReceiver(new NT4Publisher());
    }

    Logger.start();
    Logger.recordOutput("Robot/name", thisRobot.asString());
    WebServer.start(5800, new File(Filesystem.getDeployDirectory(), "/elastic").getPath());

    if (isSimulation())  {
      DriverStation.silenceJoystickConnectionWarning(true);
    }
  }

  public static Robots getRobot() {
    return thisRobot;
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    theRobotContainer.periodic();
  }

  @Override
  public void disabledInit() {
    theRobotContainer.disabledRunningLights();
    theRobotContainer.setMotorBrake(true);
    disabledTimer.reset();
    disabledTimer.start();
  }

  @Override
  public void disabledPeriodic() {
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME)) {
      theRobotContainer.setMotorBrake(false);
      disabledTimer.stop();
      disabledTimer.reset();
    }

     theRobotContainer.periodic();
     theRobotContainer.disabledRunningLights();
     theRobotContainer.initializeRobotPositionBasedOnAutoRoutine();
  }

  @Override
  public void autonomousInit() {
    theRobotContainer.setMotorBrake(true);
    autoRoutine = theRobotContainer.getAutonomousCommand();
    theRobotContainer.getShooter().reachedSpeed = false;

    if (autoRoutine != null) {
      autoRoutine.schedule();
    }
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void teleopInit() {
    theRobotContainer.setMotorBrake(true);
    if (autoRoutine != null) {
      autoRoutine.cancel();
    } 
    else {
      CommandScheduler.getInstance().cancelAll();
    }
    theRobotContainer.allianceLights();
  }

  @Override
  public void teleopPeriodic() {
    theRobotContainer.rollingBack();
  }

  @Override
  public void utilityInit()  {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void utilityPeriodic() {
  }

  @Override
  public void simulationInit() {
  }

  @Override
  public void simulationPeriodic() {
  }
}
