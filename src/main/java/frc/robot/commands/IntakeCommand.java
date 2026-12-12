package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeCommand extends Command {
    private IntakeSubsystem intakeSubsystem;
    private Supplier<Boolean> openClawButton;

    public IntakeCommand(IntakeSubsystem intakeSubsystem, Supplier<Boolean> openClawButton) {
        this.intakeSubsystem = intakeSubsystem;
        this.openClawButton = openClawButton;
        addRequirements(intakeSubsystem);
    }

    @Override
    public void initialize() {
        intakeSubsystem.setSpeed(0);
    }

    @Override
    public void execute() {
        if (openClawButton.get()) {
            // If button is held, the claw opens
            intakeSubsystem.openClaw();
        } else {
            // If not held, the claw closes
            intakeSubsystem.closeClaw();
        }

        // output claw angle for testing
        double clawAngle = intakeSubsystem.getClawAngle();
        double clawRotation = intakeSubsystem.getArmRotations();
        SmartDashboard.putNumber("Arm Angle", clawAngle);
        SmartDashboard.putNumber("Arm Rotations", clawRotation);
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
