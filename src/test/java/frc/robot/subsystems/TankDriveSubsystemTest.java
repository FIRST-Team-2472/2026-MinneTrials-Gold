package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertNotNull;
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
 * Unit test scaffolding for {@link TankDriveSubsystem}.
 *
 * <p>Students: Use this class to test drivetrain motor power calculations, encoder distance/speed
 * conversions, acceleration limiting, and pose estimation in simulation.
 */
class TankDriveSubsystemTest {

  private TankDriveSubsystem tankDriveSubsystem;

  @BeforeAll
  static void initHal() {
    // Initialize WPILib's simulated Hardware Abstraction Layer (HAL) for desktop tests.
    // On the roboRIO this happens automatically, but unit tests must start it before using WPILib.
    assertTrue(HAL.initialize(500, 0), "WPILib HAL should initialize for desktop tests");
  }

  @BeforeEach
  void setUp() {
    // Reset CommandScheduler and pause sim time so AccelLimiter/pose updates are deterministic.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    SimHooks.pauseTiming();
    tankDriveSubsystem = new TankDriveSubsystem();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    // Release SparkMax/Pigeon2 handles so subsequent tests can reuse the same CAN IDs.
    if (tankDriveSubsystem != null) {
      tankDriveSubsystem.close();
    }
    SimHooks.resumeTiming();
  }

  @Test
  void subsystemInitializesAtOrigin() {
    assertNotNull(tankDriveSubsystem.getPosition());
  }

  @Test
  @Disabled("TODO (Students): Implement test for setMotorPower driving straight vs turning")
  void setMotorPowerAppliesDriveAndTurn() {
    // TODO: Call tankDriveSubsystem.setMotorPower(drivePower, turnPower), step simulation time
    // with SimHooks.stepTiming(0.02), and verify left/right motor outputs or SmartDashboard values.
  }

  @Test
  @Disabled("TODO (Students): Implement test for AccelLimiter rate limiting")
  void setAccelerationLimitRestrictsSuddenChanges() {
    // TODO: Call setAccelerationLimit(...), command a step change in motor power, and verify the
    // output ramps gradually over multiple 20ms steps rather than jumping immediately.
  }

  /*
   * Additional tests students should consider for TankDriveSubsystem:
   * - Verify getLeftDist() and getRightDist() convert encoder rotations using kWheelCircumference and kGearRatio.
   * - Verify getSpeed() converts RPM to meters per second accurately.
   * - Verify periodic() updates DifferentialDrivePoseEstimator when simulated encoder distances or gyro angle change.
   * - Verify TankDriveCommand applies OperatorConstants.kDeadband and DriveConstants.kDriveMod, and stops motors in end().
   * - Verify negative turnPower turns in the opposite direction of positive turnPower (arcade mixing: left = drive + turn, right = drive - turn).
   */
}
