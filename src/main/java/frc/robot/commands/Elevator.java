// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.TankDriveSubsystem;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

/** An example command that uses an example subsystem. */
public class Elevator extends Command {

  private final ElevatorSubsystem m_subsystem;
  private final TankDriveSubsystem tankDriveSubsystem;
  Supplier<Double> joystickY;
  double height;

  public Elevator(ElevatorSubsystem subsystem, TankDriveSubsystem tankDriveSubsystem, Supplier<Double> joystickY) {
    m_subsystem = subsystem;
    this.tankDriveSubsystem = tankDriveSubsystem;
    this.joystickY = joystickY;

    addRequirements(subsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    height = 0;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    height = m_subsystem.getHeight();
    SmartDashboard.putNumber("height", height);

    double newDriveLimit = DriveConstants.kMinAccelerationLimit - height * ElevatorConstants.kHeightAccelLimitMod;
    SmartDashboard.putNumber("max acceleration", newDriveLimit);
    tankDriveSubsystem.setAccelerationLimit(newDriveLimit);

    if (Math.abs(joystickY.get()) > ElevatorConstants.kDeadband) {
      height -= joystickY.get() * ElevatorConstants.kSpeedMod;
    }

    height = MathUtil.clamp(height, 0, ElevatorConstants.kMaxHeight);

    m_subsystem.calcSpeed(height);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_subsystem.setSpeed(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
