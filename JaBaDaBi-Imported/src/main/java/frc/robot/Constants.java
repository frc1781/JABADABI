// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.HashMap;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.FeedForwardConfig;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import swervelib.math.Matter;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This
 * class should not be used for any other purpose. All constants should be
 * declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final Vision USING_VISION = Vision.PHOTON_VISION;
  public static final boolean UPDATE_HEADING_FROM_VISION = true; // if false heading is only from gyro
  public static final boolean GET_INITIAL_POSE_FROM_AUTO_ROUTINE = false;
  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592; // 32lbs * kg per pound
  public static final Matter CHASSIS = new Matter(new Translation3d(0, 0, Units.inchesToMeters(8)), ROBOT_MASS);
  public static final double LOOP_TIME = 0.13; // s, 20ms + 110ms sprk max velocity lag
  public static final double MAX_SPEED = Units.feetToMeters(14.5);
  public static final int LED_LENGTH = 150; // i know this is supposed to be inside of a class buit this is the only led
                                            // constant so its fine
  // Maximum speed of the robot in meters per second, used to limit acceleration.

  // public static final class AutonConstants
  // {
  //
  // public static final PIDConstants TRANSLATION_PID = new PIDConstants(0.7, 0,
  // 0);
  // public static final PIDConstants ANGLE_PID = new PIDConstants(0.4, 0, 0.01);
  // }

  public static final class DrivebaseConstants {

    // Hold time on motor brakes when disabled
    public static final double WHEEL_LOCK_TIME = 10; // seconds
  }

  public static class OperatorConstants {

    // Joystick Deadband
    public static final double DEADBAND = 0.1;
    public static final double LEFT_Y_DEADBAND = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;
    public static final double TURN_CONSTANT = 6;
  }

  public static class Sensation {
    public static final int LEFT_TOF = 71;
    public static final int CENTER_TOF = 72;
    public static final int RIGHT_TOF = 73;
    // change ids
  }

  public static class Conveyor {
    public static final int MOTOR_CAN_ID = 46;
  }

  public static class Shooter {
    public static final int SHOOTER_1_CAN_ID = 41;
    public static final int SHOOTER_2_CAN_ID = 42;
    public static final int MOTORHOOD_CAN_ID = 86;
    public static final int HOOD_PWM = 4;

    public static final double V = 0.12;
    public static final double P = 0.4;

  }

  public static class Loader {
    public static final int MOTOR_CAN_ID = 43;

    public static final int S = 0;
    public static final int V = 0;
    public static final int A = 0;
    public static final int P = 0;
  }

  public static class Deploy {
    public static final int DEPLOY_MOTOR_CAN_ID = 47;
    public static final double P = 0.4;
    public static final double I = 0;
    public static final double D = 0;
    public static final double G = 0.04;

    public static final double COLLECT_SET_POINT = 0.135;
    public static final double AGITATE_LOW = COLLECT_SET_POINT + 0.2;
    public static final double TUCKED_IN_SET_POINT = 0.7;
    public static final double AGITATE_HIGH = TUCKED_IN_SET_POINT - 0.06;
    public static final double AGITATE_PERIOD = 0.7;
    public static final double HALF_WAY_SET_POINT = TUCKED_IN_SET_POINT - 0.2;
  }

  public static class Intake {
    public static final int INTAKE_MOTOR_CAN_ID = 44;
  }

  public static class Climber {
    public static final int MOTOR_LEFT = 50;
    // public static final int MOTOR_RIGHT = 51;

    public static final double INCHES_PER_REVOLUTION_PER_SECOND = 0.05 * 60;
    public static final double INCHES_PER_REVOLUTION = 0.05;

    public static final double P = 0.0;
    public static final double I = 0;
    public static final double D = 0;
    public static final double F = 0.0042;

    public static final ClosedLoopConfig CLOSED_LOOP_CONFIG = new ClosedLoopConfig()
        .p(P)
        .i(I)
        .d(D);

    public static final FeedForwardConfig FEED_FORWARD_CONFIG = new FeedForwardConfig().kV(F);

  }

  public enum Vision {
    NO_VISION,
    PHOTON_VISION,
    LIMELIGHT_VISION
  }

  public static class Positions {
    private static final HashMap<String, Pose2d> startingPoseOfAuto;

    static {
      startingPoseOfAuto = new HashMap<String, Pose2d>();
      startingPoseOfAuto.put("StandardLeft", new Pose2d(7.2, 7.5, Rotation2d.fromDegrees(-90)));
      startingPoseOfAuto.put("StandardRight", new Pose2d(7.2, 0.5, Rotation2d.fromDegrees(90)));
      startingPoseOfAuto.put("StandardCenter", new Pose2d(7.165, 4, Rotation2d.fromDegrees(180)));
    }

    public static Optional<Pose2d> getPositionForRobot(String autoName) {
      Pose2d startingPose = startingPoseOfAuto.get(autoName);
      if (startingPose == null) {
        return Optional.empty();
      } else {
        return Optional.of(startingPose);
      }

    }
  }
}