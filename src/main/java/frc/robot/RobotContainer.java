// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.IntakeCommand;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.commands.Elevator;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.commands.TankDriveCommand;
import frc.robot.commands.DriveForwardAuto;
import frc.robot.subsystems.TankDriveSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.Joystick;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();
  private final TankDriveSubsystem tankDriveSubsystem = new TankDriveSubsystem();

  private final Joystick leftJoystick = new Joystick(OperatorConstants.kLeftJoystickPort);
  private final Joystick righJoystick = new Joystick(OperatorConstants.kRightJoystickPort);
  private final XboxController xboxController = new XboxController(OperatorConstants.kXboxControllerPort);
  SendableChooser<Command> autoChooser;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    intializeAutos();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link
   * CommandXboxController
   * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or
   * {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    IntakeCommand intakeCmd = new IntakeCommand(intakeSubsystem, () -> xboxController.getAButton());
    intakeSubsystem.setDefaultCommand(intakeCmd);
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    elevatorSubsystem.setDefaultCommand(new Elevator(elevatorSubsystem, tankDriveSubsystem, () -> xboxController.getLeftY(), () -> xboxController.getYButton()));

    tankDriveSubsystem.setDefaultCommand(new TankDriveCommand(
        tankDriveSubsystem,
        () -> -leftJoystick.getY(),
        () -> righJoystick.getX()));
  }

  private void intializeAutos(){
    autoChooser = new SendableChooser<>();
    autoChooser.addOption("Drive forward", new DriveForwardAuto(tankDriveSubsystem));

    SmartDashboard.putData(autoChooser);
  }
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
