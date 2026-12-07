package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeCommand extends Command {
    private final int maxClawAngle = Constants.IntakeConstants.maxArmAngle;

    private IntakeSubsystem intakeSubsystem;
    private Supplier<Boolean> openClawButton;

    public IntakeCommand(IntakeSubsystem intakeSubsystem, Supplier<Boolean> openClawButton) {
        this.intakeSubsystem = intakeSubsystem;
        this.openClawButton = openClawButton;
        addRequirements(intakeSubsystem);
    }

    // Gets the current angle based on amount of revolutions
    private double getAngle(double rev) {
        // Assume if `pos` (or revolutions) is 1,
        // then the angle would be 360 degrees;
        // 0.5 revolutions would be 180 degrees...
        return Math.toDegrees(rev * Math.PI * 2);
    }

    @Override
    public void initialize() {
        intakeSubsystem.setSpeed(0);
    }

    @Override
    public void execute() {
        double encoderPos = intakeSubsystem.getArmRotations();
        double clawAngle = getAngle(encoderPos);
        SmartDashboard.putNumber("Arm Angle (test)", clawAngle);
        System.out.println(encoderPos);

        // Of course, if the claw angle reaches the min/max limits, the motor stops
        // (unless if the motor direction changes)
        if (!openClawButton.get()) {
            // If button is held, the claw opens
            if (clawAngle > maxClawAngle) { // aka if encoder position reaches 0.333
                intakeSubsystem.setSpeed(0);
            } else {
                intakeSubsystem.setSpeed(0.5);
            }
        } else {
            // If not held, the claw closes
            if (clawAngle < 0) {
                intakeSubsystem.setSpeed(0);
            } else {
                intakeSubsystem.setSpeed(-0.5);
            }
        }
    }

    @Override
    public void end(boolean interrupted) {
        intakeSubsystem.setSpeed(0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
