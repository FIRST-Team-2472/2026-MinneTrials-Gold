package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class IntakeSubsystem extends SubsystemBase {
    private final int armMotorPortId = Constants.IntakeConstants.armMotorPortId;
    private final int armSpeedLimit = Constants.IntakeConstants.armSpeedLimit;
    private final int maxArmAngle = Constants.IntakeConstants.maxArmAngle;

    // Assume that there's 1 arm motor and an encoder* to limit angles
    // *If button is implemented, use `DigitalInput` instead for binding physical button presses from the arm

    public SparkMax armMotor = new SparkMax(armMotorPortId, MotorType.kBrushless);
    public RelativeEncoder armEncoder;
    //public DigitalInput armButton;

    // Gets the current angle based on amount of revolutions
    private double getAngle(double rev) {
        // Assume if `pos` (or revolutions) is 1,
        // then the angle would be 360 degrees;
        // 0.5 revolutions would be 180 degrees...
        return Math.toDegrees(rev * Math.PI * 2);
    }

    public IntakeSubsystem() {
        SparkMaxConfig armConfig = new SparkMaxConfig();
        armConfig.smartCurrentLimit(armSpeedLimit);
        armConfig.idleMode(IdleMode.kBrake);

        armMotor.configure(armConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        armEncoder = armMotor.getEncoder();
    }

    // Sets the arm motor speed
    public void setSpeed(double power) {
        armMotor.set(power);
    }

    // Gets the amount of revolutions from the motor
    public double getArmRotations() {
        return armEncoder.getPosition();
    }

    // Gets the current angle of the claw (in degrees)
    public double getClawAngle() {
        double encoderPos = getArmRotations();
        return getAngle(encoderPos);
    }

    // The following methods open/close the claw
    // The claw stops if certain angles are reached until they move the opposite direction

    // Continuously opens the claw
    public void openClaw() {
        if (getClawAngle() >= Constants.IntakeConstants.maxArmAngle) {
            armMotor.set(0);
        } else {
            armMotor.set(0.1);
        }
    }

    // Continuously closes the claw
    public void closeClaw() {
       if (getClawAngle() <= Constants.IntakeConstants.minArmAngle) {
            armMotor.set(0);
        } else {
            armMotor.set(-0.1);
        }
    }

}
