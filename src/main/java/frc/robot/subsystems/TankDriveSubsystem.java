package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.AccelLimiter;
import frc.robot.MotorPowerController;
import frc.robot.Constants.DriveConstants;

import com.ctre.phoenix6.hardware.Pigeon2;

public class TankDriveSubsystem extends SubsystemBase {

    private SparkMax leftDriveMotor = new SparkMax(DriveConstants.kLeftDriveMotorId, MotorType.kBrushless);
    private SparkMax rightDriveMotor = new SparkMax(DriveConstants.kRightDriveMotorId, MotorType.kBrushless);
    private RelativeEncoder leftEncoder = leftDriveMotor.getEncoder();
    private RelativeEncoder rightEncoder = rightDriveMotor.getEncoder();
    private Pigeon2 gyro = new Pigeon2(DriveConstants.kPigeonID);
    DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(Units.inchesToMeters(DriveConstants.kTrackWidth));
    DifferentialDrivePoseEstimator poseEstimator;

    AccelLimiter leftLimiter, rightLimiter;

    PIDController motorPowerController;

    public TankDriveSubsystem() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit(35);
        config.idleMode(IdleMode.kBrake);
        leftDriveMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightDriveMotor.configure(config.inverted(true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        poseEstimator = new DifferentialDrivePoseEstimator(kinematics, getRotation(), Units.inchesToMeters(getLeftDist()), Units.inchesToMeters(getRightDist()), new Pose2d());
    
        leftLimiter = new AccelLimiter(DriveConstants.kMinAccelerationLimit);
        rightLimiter = new AccelLimiter(DriveConstants.kMinAccelerationLimit);

        motorPowerController = new PIDController(0.1, 0, 0);
    }

    public void setMotorPower(double drivePower, double turnPower) { // sets power of the drive motors
        //drivePower = motorPowerController.calculate(getSpeed(), drivePower); //this getSpeed() was negative for some reason
        
        //factor in the turn power to create turning
        double leftPower = drivePower + turnPower;
        double rightPower = drivePower - turnPower;
        SmartDashboard.putNumber("leftPower", leftPower);
        SmartDashboard.putNumber("rightPower", rightPower);

        leftPower = leftLimiter.calculate(leftPower); //limit acceleration
        rightPower = rightLimiter.calculate(rightPower);
        
        //leftPower = MathUtil.clamp(leftPower, -DriveConstants.kMaxDrivePower, DriveConstants.kMaxDrivePower);
        //rightPower = MathUtil.clamp(rightPower, -DriveConstants.kMaxDrivePower, DriveConstants.kMaxDrivePower);

        leftDriveMotor.set(leftPower); //kDriveMod is the power limit for the motors
        rightDriveMotor.set(rightPower);
    }

    @Override
    public void periodic() { // periodically update the pose
        poseEstimator.update(getRotation(), Units.inchesToMeters(getLeftDist()), Units.inchesToMeters(getRightDist()));
    }

    public Pose2d getPosition() {
        return poseEstimator.getEstimatedPosition();
    }

    public Rotation2d getRotation() {
        return gyro.getRotation2d();
    }

    public double getLeftDist() { // gets left wheel's distance traveled
        return leftEncoder.getPosition() * DriveConstants.kWheelCircumference / DriveConstants.kGearRatio;
    }

    public double getRightDist() { // gets right wheel's distance traveled
        return rightEncoder.getPosition() * DriveConstants.kWheelCircumference / DriveConstants.kGearRatio;
    }

    public double getSpeed() {
        double leftV = leftEncoder.getVelocity();
        double rightV = rightEncoder.getVelocity(); // how fast wheel move yes

        double inchSpeed = (leftV + rightV) / 2 / DriveConstants.kGearRatio * DriveConstants.kWheelCircumference; // calculate speed in inches per minute
        return Units.inchesToMeters(inchSpeed) / 60; // divide by 60 to convert from per minute to per second
    }

    public void setAccelerationLimit(double limit) {
        leftLimiter.setLimit(limit);
        rightLimiter.setLimit(limit);
    }

    public double getLeftMotorOutput() {
        return leftDriveMotor.get();
    }

    public double getRightMotorOutput() {
        return rightDriveMotor.get();
    }

    public void close() {
        leftDriveMotor.close();
        rightDriveMotor.close();
        gyro.close();
    }
}
