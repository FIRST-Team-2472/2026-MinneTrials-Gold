# 2026-MinneTrials-Gold

FRC Team 2472 robot code for MinneTrials 2026.

## Unit Testing & Debugging Guide

This repository includes JUnit 5 unit test scaffolding for each subsystem (`TankDriveSubsystem`, `ElevatorSubsystem`, `IntakeSubsystem`) and a full-flow integration test (`RobotFullFlowTest`) in `src/test/java/`.

### First-Time Setup

Before running or debugging tests in VS Code, extract the WPILib native simulation libraries (`build/jni/release`) once:

- **Windows (PowerShell / Command Prompt):**
  ```powershell
  .\gradlew.bat test
  ```
- **macOS / Linux:**
  ```bash
  ./gradlew test
  ```
  *(Alternatively, run **WPILib: Build Robot Code** from the VS Code Command Palette.)*

### Running Unit Tests

- **Command line (all tests):**
  ```powershell
  .\gradlew.bat test
  ```
- **Command line (single test class):**
  ```powershell
  .\gradlew.bat test --tests "frc.robot.RobotFullFlowTest"
  ```
- **VS Code (JUnit / Test Runner for Java plugin):**
  1. Open the **Testing** sidebar (beaker icon) or open any `*Test.java` file.
  2. Click the **Run Test** play button next to a test method or class.
  3. `.vscode/settings.json` is pre-configured with `WPIlibUnitTests` (`-Djava.library.path=${workspaceFolder}/build/jni/release`) so tests run directly from VS Code.

### Debugging & Stepping Through Tests

1. Set breakpoints in any test file (e.g., `src/test/java/frc/robot/RobotFullFlowTest.java`) or in any subsystem/command.
2. Click **Debug Test** in the editor gutter next to `@Test` (or from the **Testing** sidebar) to step through line-by-line.
3. *(Optional CLI debugging)* Run `.\gradlew.bat test --debug-jvm` and attach a Java remote debugger to `localhost:5005`.
