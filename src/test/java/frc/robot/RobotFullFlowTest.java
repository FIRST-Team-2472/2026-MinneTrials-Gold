package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.Elevator;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.TankDriveCommand;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.TankDriveSubsystem;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Full-flow integration unit test exercising {@link TankDriveSubsystem}, {@link ElevatorSubsystem},
 * {@link IntakeSubsystem}, and their scheduled commands together through {@link CommandScheduler}.
 */
class RobotFullFlowTest {

  private TankDriveSubsystem tankDriveSubsystem;
  private ElevatorSubsystem elevatorSubsystem;
  private IntakeSubsystem intakeSubsystem;

  @BeforeAll
  static void initHal() {
    // WPILib subsystems, sensors, and CommandScheduler rely on the native C++ HAL.
    // On a roboRIO, RobotBase initializes it automatically; in desktop JUnit tests we must
    // initialize the simulated HAL once (500ms timeout) before creating any WPILib objects.
    assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize for desktop tests");
  }

  @BeforeEach
  void setUp() {
    // Clear any commands/subsystems left over from earlier tests so each test starts clean.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();

    // Pause simulation time so time-based classes (AccelLimiter, SlewRateLimiter, PIDController)
    // only advance when we explicitly call SimHooks.stepTiming(...).
    SimHooks.pauseTiming();

    // CommandScheduler only executes commands while the Driver Station reports the robot is enabled.
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();

    tankDriveSubsystem = new TankDriveSubsystem();
    elevatorSubsystem = new ElevatorSubsystem();
    intakeSubsystem = new IntakeSubsystem();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();

    // Close motor/sensor handles so later tests can recreate subsystems on the same CAN IDs
    // (REV SparkMax throws IllegalStateException if a CAN ID is opened twice without closing).
    if (tankDriveSubsystem != null) {
      tankDriveSubsystem.close();
    }
    if (elevatorSubsystem != null) {
      elevatorSubsystem.close();
    }
    if (intakeSubsystem != null) {
      intakeSubsystem.close();
    }

    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  @Test
  void teleopFullFlowCoordinatesDriveElevatorAndIntakeCommands() {
    AtomicBoolean openClaw = new AtomicBoolean(false);
    AtomicReference<Double> elevatorStickY = new AtomicReference<>(0.0);
    AtomicBoolean elevatorBypass = new AtomicBoolean(false);
    AtomicReference<Double> driveStickY = new AtomicReference<>(0.0);
    AtomicReference<Double> turnStickX = new AtomicReference<>(0.0);

    IntakeCommand intakeCommand = new IntakeCommand(intakeSubsystem, openClaw::get);
    Elevator elevatorCommand =
        new Elevator(elevatorSubsystem, tankDriveSubsystem, elevatorStickY::get, elevatorBypass::get);
    TankDriveCommand tankDriveCommand =
        new TankDriveCommand(tankDriveSubsystem, driveStickY::get, turnStickX::get);

    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.schedule(intakeCommand, elevatorCommand, tankDriveCommand);

    // 1. Open claw: at 0 deg (< maxArmAngle 8000), IntakeCommand drives armMotor at +0.2.
    openClaw.set(true);
    SimHooks.stepTiming(0.02);
    scheduler.run();
    assertEquals(0.2, intakeSubsystem.armMotor.get(), 1e-6);
    assertEquals(0.0, SmartDashboard.getNumber("Arm Angle", -1.0), 1e-6);

    // 2. Release claw button: at 0 deg (<= minArmAngle 150), closeClaw() holds motor at 0.0.
    openClaw.set(false);
    SimHooks.stepTiming(0.02);
    scheduler.run();
    assertEquals(0.0, intakeSubsystem.armMotor.get(), 1e-6);

    // 3. Command elevator up & drive forward simultaneously.
    // Elevator updates TankDriveSubsystem's acceleration limit based on current height.
    elevatorStickY.set(-1.0);
    driveStickY.set(0.8);
    turnStickX.set(0.0);
    for (int i = 0; i < 5; i++) {
      SimHooks.stepTiming(0.02);
      scheduler.run();
    }

    assertEquals(0.8, SmartDashboard.getNumber("max acceleration", -1.0), 1e-6);
    // Drive power = 0.8 * kDriveMod (0.5) = 0.4 on both sides with zero turn.
    assertEquals(0.4, SmartDashboard.getNumber("leftPower", -1.0), 1e-6);
    assertEquals(0.4, SmartDashboard.getNumber("rightPower", -1.0), 1e-6);
    assertNotNull(tankDriveSubsystem.getPosition());

    // 4. Disable / cancel all commands and verify safe stop.
    scheduler.cancelAll();
    SimHooks.stepTiming(0.02);
    scheduler.run();
    assertEquals(0.0, intakeSubsystem.armMotor.get(), 1e-6);
  }

  @Test
  void commandExecuteLoopsCompoundChangesOverTime() {
    // Example: Using a loop to test how repeated CommandScheduler.run() -> execute() calls
    // compound state changes over simulated 20ms robot loops.
    AtomicReference<Double> driveStickY = new AtomicReference<>(0.8); // Target motor power = 0.8 * 0.5 = 0.4
    AtomicReference<Double> turnStickX = new AtomicReference<>(0.0);

    TankDriveCommand tankDriveCommand =
        new TankDriveCommand(tankDriveSubsystem, driveStickY::get, turnStickX::get);

    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.schedule(tankDriveCommand);

    double previousLeftOutput = 0.0;
    // Run 25 loops * 0.02s = 0.50s total.
    // With kMinAccelerationLimit = 0.8/s, each 20ms tick can increase output by at most 0.016.
    for (int step = 0; step < 25; step++) {
      SimHooks.stepTiming(0.02);
      scheduler.run();

      double currentLeftOutput = tankDriveSubsystem.getLeftMotorOutput();
      assertTrue(
          currentLeftOutput > previousLeftOutput,
          "Motor output should compound upward on step " + step);

      if (step == 0) {
        // After 1 tick (0.02s), AccelLimiter caps output well below the 0.4 target.
        assertEquals(0.016, currentLeftOutput, 1e-3);
      }

      previousLeftOutput = currentLeftOutput;
    }

    // After 0.50s (25 * 0.016 = 0.40), the compounded output reaches the 0.4 target.
    assertEquals(0.4, tankDriveSubsystem.getLeftMotorOutput(), 1e-3);
    assertEquals(0.4, tankDriveSubsystem.getRightMotorOutput(), 1e-3);
  }

  /*
   * Additional full-flow and integration tests students should consider:
   * - Autonomous flow: Verify RobotContainer.getAutonomousCommand() schedules and runs the selected
   *   auto command when DriverStationSim.setAutonomous(true) is set.
   * - High-elevator drive limiting: Simulate a non-zero elevator height (e.g., 10.0) and verify
   *   Elevator reduces TankDriveSubsystem's acceleration limit and slows drivetrain ramp-up.
   * - Simultaneous driving and turning: Verify TankDriveCommand + TankDriveSubsystem with both
   *   leftJoystickY and rightJoystickX active produces asymmetric left/right power and updates pose.
   * - RobotContainer binding verification: Instantiate RobotContainer and verify default commands
   *   are registered on all three subsystems.
   * - Disabled safety: Transition DriverStationSim.setEnabled(false) mid-motion and verify all
   *   subsystem motors command 0 output.
   */
}
