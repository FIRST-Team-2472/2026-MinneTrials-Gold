// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kXboxControllerPort = 0;
    public static final int kLeftJoystickPort = 1;
    public static final int kRightJoystickPort = 2;
    public static final double kDeadband = 0.1;
    }
    public static class ElevatorConstants {
        public static final double kMaxHeight = 16.8;
        public static final int kMotorID = 55;
        public static final double kMaxSpeed = 0.8;
        public static final double kWheelCircumference = Math.PI*0.75;
        public static final int kGearRatio = 9;
        public static final double kMaxAcceleration = 0.8;
        public static final double kDeadband = 0.1;
        public static final int kCurrentLimit = 35;
        public static final double kSpeedMod = 1.8; // Multiplied by the controller value to make the elevator move faster
        public static final double kHeightAccelLimitMod = 0.03;
    }

  public static class DriveConstants {
    public static final int kLeftDriveMotorId = 4;
    public static final int kRightDriveMotorId = 6;
    public static final int kPigeonID = 13;

    public static final int kGearRatio = 12;

    public static final double kTrackWidth = 22.5; // inches
    public static final double kWheelCircumference = 18.8; // inches

    public static final double kMinAccelerationLimit = 0.8; //metres per second (10.5 ft/s or or 126 in/s)
    public static final double kMaxDrivePower = 3.2; //motor power (should limit to 10.5ft/s)

    public static final double kDriveMod = 0.5; //limits drive power based on %
  }

  public static class IntakeConstants {
    public static final int armMotorPortId = 3;
    public static final int armSpeedLimit = 1;
    public static final int maxArmAngle = 8000;
    public static final int minArmAngle = 150;
  }
}

