// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.math.MathUtil;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase {

  private TalonFX elevatorMotor;
  private PIDController elevatorController;
  private SlewRateLimiter speedLimiter;

  public ElevatorSubsystem() {
    elevatorMotor = new TalonFX(ElevatorConstants.kMotorID);
    TalonFXConfiguration Config = new TalonFXConfiguration();
    CurrentLimitsConfigs Limits = new CurrentLimitsConfigs();
    Limits.StatorCurrentLimit = ElevatorConstants.kCurrentLimit;
    Config.withCurrentLimits(Limits);
    elevatorMotor.getConfigurator().apply(Config);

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
    return elevatorMotor.getPosition().getValueAsDouble() * ElevatorConstants.kWheelCircumference
        / ElevatorConstants.kGearRatio;
  }

  public void resetEncoder() {
    elevatorMotor.setPosition(0);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }

  public void close() {
    elevatorMotor.close();
  }
}
