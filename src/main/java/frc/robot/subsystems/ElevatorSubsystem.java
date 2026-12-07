// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase {

  private SparkMax elevatorMotor;
  private PIDController elevatorController;
  private SlewRateLimiter speedLimiter;

  /** Creates a new ExampleSubsystem. */
  public ElevatorSubsystem() {
    elevatorMotor = new SparkMax(ElevatorConstants.kMotorID, MotorType.kBrushless);
    SparkMaxConfig config = new SparkMaxConfig();
    config.smartCurrentLimit(35);
    config.idleMode(IdleMode.kBrake);
    elevatorMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    elevatorController = new PIDController(0.1, 0, 0);
    speedLimiter = new SlewRateLimiter(ElevatorConstants.kMaxAcceleration);
  }

  public void calcSpeed(double height) {
    double speed = elevatorController.calculate(getHeight(), height);
    speed = speedLimiter.calculate(speed);
    speed = MathUtil.clamp(speed, -ElevatorConstants.kMaxSpeed, ElevatorConstants.kMaxSpeed);
    setSpeed(speed);
  }

  public void setSpeed(double power) {
    elevatorMotor.set(power);
  }

  public double getHeight() {
    return elevatorMotor.getEncoder().getPosition() * ElevatorConstants.kWheelCircumference
        / ElevatorConstants.kGearRatio;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
