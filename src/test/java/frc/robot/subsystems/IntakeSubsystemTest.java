package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;

/**
 * Unit test scaffolding for {@link IntakeSubsystem}.
 *
 * <p>Students: Use this class to test claw angle conversions, open/close motor commands, and
 * soft-limit protections at minArmAngle and maxArmAngle.
 */
class IntakeSubsystemTest {

  private IntakeSubsystem intakeSubsystem;

  @BeforeAll
  static void initHal() {
    // Initialize WPILib's simulated Hardware Abstraction Layer (HAL) for desktop tests.
    // On the roboRIO this happens automatically, but unit tests must start it before using WPILib.
    assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize for desktop tests");
  }

  @BeforeEach
  void setUp() {
    // Reset CommandScheduler and pause sim time so each test starts in a clean, deterministic state.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    SimHooks.pauseTiming();
    intakeSubsystem = new IntakeSubsystem();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    // Release SparkMax handle so subsequent tests can reuse the same CAN ID.
    if (intakeSubsystem != null) {
      intakeSubsystem.close();
    }
    SimHooks.resumeTiming();
  }

  @Test
  void initialClawAngleStartsAtZero() {
    assertEquals(0.0, intakeSubsystem.getClawAngle(), 1e-6);
  }

  @Test
  @Disabled("TODO (Students): Implement test for openClaw stopping at maxArmAngle")
  void openClawStopsAtMaxAngle() {
    // TODO: Simulate encoder rotations >= maxArmAngle (8000 deg) and verify openClaw() sets
    // armMotor speed to 0 instead of 0.2.
  }

  @Test
  @Disabled("TODO (Students): Implement test for closeClaw stopping at minArmAngle")
  void closeClawStopsAtMinAngle() {
    // TODO: Verify closeClaw() drives at -0.2 when angle > minArmAngle (150 deg), and stops (0)
    // when angle <= minArmAngle.
  }

  /*
   * Additional tests students should consider for IntakeSubsystem & IntakeCommand:
   * - Verify getClawAngle() converts 1 motor rotation to 360 degrees (or check if gear ratio is needed).
   * - Verify setSpeed(power) passes the expected duty cycle to armMotor.
   * - Verify IntakeCommand calls openClaw() when button supplier is true and closeClaw() when false.
   * - Verify IntakeCommand.initialize() and IntakeCommand.end() set motor speed to 0.
   * - Check Constants.IntakeConstants.armSpeedLimit (currently 1 amp) and verify whether it behaves as expected in sim.
   */
}
