# Team 5135 robot code

Java code for our 2026 (REBUILT) swerve robot, and the base for our next one.

- **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**: how the code works
- **[docs/NEW_SEASON.md](docs/NEW_SEASON.md)**: how to reuse it for a new game and a new robot

It uses command-based WPILib with [AdvantageKit](https://docs.advantagekit.org/), which logs every
sensor so a match can be replayed afterwards. The same code runs on the robot, in a physics
simulation, and in log replay.

## Getting started

1. Install [WPILib 2026](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html).
   It includes Java 17, VS Code and AdvantageScope.
2. Clone this repository and open the folder in **WPILib VS Code 2026**.
3. Run the simulation (below) to check that everything works.

Run these in a terminal in the project folder. If it can't find Java, open the terminal inside WPILib
VS Code.

| Command | What it does |
| --- | --- |
| `.\gradlew.bat simulateJava` | Runs the robot in simulation |
| `.\gradlew.bat test` | Runs the unit tests (about 2 minutes) |
| `.\gradlew.bat build` | Compiles everything and runs the tests |
| `.\gradlew.bat deploy` | Puts the code on the robot (connect to its network first) |
| `.\gradlew.bat spotlessApply` | Formats the code. Every build also does this |

On macOS and Linux use `./gradlew` instead. The first build needs internet to download libraries.

## Where things are

```text
src/main/java/frc/
  lib/                 Reusable code: motors, logging, power, autos, simulation
  robot/               This robot and this game
    Robot.java           Starts everything and runs the 20 ms loop
    RobotContainer.java  Creates the cameras and autos, binds the buttons
    SuperStructure.java  Commands that use several mechanisms together
    RobotState.java      Where the robot is, and how to aim from there
    Constants.java       Robot, field and mode settings
    canbus/              Every CAN ID, and the order devices are wired in
    controllers/         Button layouts
    subsystems/          One folder per mechanism
    auto/, commands/, simulation/
src/main/deploy/       Files copied to the robot: shot tables, paths, pathfinding grid
src/test/java/         Unit tests
tools/                 Python scripts: pathfinding grid, vision calibration
ascope_assets/         3D robot model for AdvantageScope
vendordeps/            Vendor library versions
```

## Driving

Choose a layout in the **Controller** dropdown on the dashboard. The robot starts with **Xbox**:

| Control | Action |
| --- | --- |
| Left stick / right stick | Drive / turn |
| Left bumper (hold) | Aim at the hub and shoot |
| B (hold) | Aim and ferry fuel to our side |
| Right trigger (hold) | Intake |
| Right bumper (hold) | Close the intake |
| X (hold) | Run the intake and feeder backwards |
| Right stick press (hold) | Cross the nearest bump |
| Start | Reset the gyro heading |
| Back | Re-home the intake |

Simulation starts with a different layout, in
[SimulationController](src/main/java/frc/robot/controllers/SimulationController.java).

**Choosing an auto:** on the dashboard pick `Auto/Start`, then up to five parts in `Auto/Part 1` to
`Auto/Part 5`. `Auto/Preset` picks a ready-made routine instead.

**Dashboard:** in Elastic use File > Load Layout From Robot. It has four tabs: Pre-Match, Teleop,
Overrides and Pit.

**Overrides** are switches under `SmartDashboard/Overrides`, such as Disable Vision and Robot Relative
Drive. Most of them show a warning while they are on.

**Pit check:** enabling Test mode moves every mechanism and reports what passed. Keep people clear of
the robot. Its options are at the top of
[SelfTest](src/main/java/frc/robot/commands/SelfTest.java).

## Making a change

1. Create a branch: `git switch -c my-change`.
2. Make the change, and try it in simulation.
3. Run `.\gradlew.bat test`.
4. Commit, push, and open a pull request.

GitHub runs the tests on every push and pull request
([tests.yml](.github/workflows/tests.yml)). The result is in the **Actions** tab.
