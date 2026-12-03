package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TankDriveSubsystem;

public class DriveForwardAuto extends Command {
    Timer timer = new Timer();
    TankDriveSubsystem tankDriveSubsystem;

    public DriveForwardAuto(TankDriveSubsystem tankDriveSubsystem) {
        this.tankDriveSubsystem = tankDriveSubsystem;
        addRequirements(tankDriveSubsystem);
    }

    @Override
    public void initialize() {
        timer.restart();
    }

    @Override
    public void execute() {
        tankDriveSubsystem.setMotorPower(0.15, 0);
    }

    @Override
    public boolean isFinished(){
        return timer.hasElapsed(1);
    }

    @Override
    public void end(boolean ddd){
        tankDriveSubsystem.setMotorPower(0, 0);
    }
}
