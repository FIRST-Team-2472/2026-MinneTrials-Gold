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
 * Unit test scaffolding for {@link ElevatorSubsystem}.
 *
 * <p>Students: Use this class to test elevator PID control, slew-rate limiting, height clamping,
 * and encoder-to-height unit conversions.
 */
class ElevatorSubsystemTest {

  private ElevatorSubsystem elevatorSubsystem;

  @BeforeAll
  static void initHal() {
    // Initialize WPILib's simulated Hardware Abstraction Layer (HAL) for desktop tests.
    // On the roboRIO this happens automatically, but unit tests must start it before using WPILib.
    assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize for desktop tests");
  }

  @BeforeEach
  void setUp() {
    // Reset CommandScheduler and pause sim time so SlewRateLimiter/PIDController are deterministic.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    SimHooks.pauseTiming();
    elevatorSubsystem = new ElevatorSubsystem();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    // Release TalonFX handle so subsequent tests can cleanly recreate the subsystem.
    if (elevatorSubsystem != null) {
      elevatorSubsystem.close();
    }
    SimHooks.resumeTiming();
  }

  @Test
  void initialHeightStartsAtZero() {
    assertEquals(0.0, elevatorSubsystem.getHeight(), 1e-6);
  }

  @Test
  @Disabled("TODO (Students): Implement test for calcSpeed clamping to kMaxSpeed")
  void calcSpeedClampsOutputToMaxSpeed() {
    // TODO: Call elevatorSubsystem.calcSpeed(largeTargetHeight) across several 20ms steps and
    // verify the motor output never exceeds ElevatorConstants.kMaxSpeed.
  }

  @Test
  @Disabled("TODO (Students): Implement test for getHeight conversion from TalonFX position")
  void getHeightConvertsMotorRotationsUsingWheelAndGearRatio() {
    // TODO: Use CTRE TalonFXSimState to set rotor position and verify getHeight() matches
    // position * kWheelCircumference / kGearRatio.
  }

  /*
   * Additional tests students should consider for ElevatorSubsystem & Elevator command:
   * - Verify SlewRateLimiter (kMaxAcceleration) prevents instantaneous jumps in motor output.
   * - Verify Elevator command ignores joystick inputs within ElevatorConstants.kDeadband.
   * - Verify Elevator command clamps target height between 0 and ElevatorConstants.kMaxHeight (16.8).
   * - Verify Elevator command reduces TankDriveSubsystem acceleration limit as height increases.
   * - Verify Elevator.end() sets elevator motor speed to 0 when interrupted.
   */
}
