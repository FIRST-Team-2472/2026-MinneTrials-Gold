package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.TankDriveSubsystem;

public class TankDriveCommand extends Command {
    
    TankDriveSubsystem tankDriveSubsystem;
    Supplier<Double> leftJoystickY;
    Supplier<Double> rightJoystickX;

    public TankDriveCommand(TankDriveSubsystem tankDriveSubsystem, Supplier<Double> leftJoystickY, Supplier<Double> rightJoystickX) {
        this.tankDriveSubsystem = tankDriveSubsystem;
        this.leftJoystickY = leftJoystickY;
        this.rightJoystickX = rightJoystickX;
        addRequirements(tankDriveSubsystem);
    }
    

    @Override
    public void initialize() {
    }

    @Override
    public void execute() {
        double drivePower = 0;
        double turnPower = 0;
        
        //set motor power based on joysticks
        if (Math.abs(leftJoystickY.get()) > OperatorConstants.kDeadband) {
            drivePower = leftJoystickY.get() * DriveConstants.kDriveMod;
        }
        if (Math.abs(rightJoystickX.get()) > OperatorConstants.kDeadband) {
            turnPower = rightJoystickX.get() * DriveConstants.kDriveMod;
        }
        
        tankDriveSubsystem.setMotorPower(drivePower, turnPower);

        SmartDashboard.putNumber("leftDist", tankDriveSubsystem.getLeftDist());
        SmartDashboard.putNumber("rightDist", tankDriveSubsystem.getRightDist());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
    @Override
    public void end(boolean param) {
        tankDriveSubsystem.setMotorPower(0, 0); //stop moving when the command ends (robot is disabled)
    }
}
