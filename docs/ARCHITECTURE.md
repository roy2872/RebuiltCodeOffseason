# How the code works

Read this before changing the code. To start a new robot from it, see [NEW_SEASON.md](NEW_SEASON.md).

## Two halves

- **`frc.lib`** is meant to work on any robot.
- **`frc.robot`** is this robot and this game. It uses `frc.lib`.

`lib` should never import from `robot`. Two files still do; see [Known problems](#known-problems).

## What happens every 20 ms

`Robot.robotPeriodic()` runs these in order:

1. `CommandScheduler` runs every subsystem's `periodic()`, which reads and logs its sensors. It then
   checks the buttons and runs the active commands.
2. `RobotContainer.periodic()` updates the overrides, auto chooser, `RobotState` and 3D view.
3. `PowerManager` shares out battery current.
4. `CanHealth` checks for disconnected CAN devices.

## Real robot, simulation and replay

`Constants.currentMode` picks one of three modes:

| Mode | When | Hardware |
| --- | --- | --- |
| `REAL` | On the robot | Real motors and sensors. Logs go to a USB stick, in `/U/logs` |
| `SIM` | On a computer | Physics models |
| `REPLAY` | On a computer with a log chosen | None. Sensor values come from the log |

This works because subsystems never talk to hardware directly. They use an **IO class**, and each mode
can use a different one:

```mermaid
flowchart LR
  C[Command] -->|setpoint| S[Subsystem]
  S --> IO[IO class]
  IO -->|REAL| M[Motor controller]
  IO -->|SIM| P[Physics model]
  L[Log file] -->|REPLAY: replaces the inputs| S
```

**The replay rule:** anything that affects a decision must come from logged inputs. If a subsystem reads
hardware directly, replay won't match what the robot did.

To replay a log, set `AKIT_LOG_PATH` to the log file and start the simulation. The result is saved next
to the log, with `_sim` added to its name:

```powershell
$env:AKIT_LOG_PATH = "C:\path\to\match.wpilog"
.\gradlew.bat simulateJava
```

Close that terminal afterwards. While the variable is set, every simulation is a replay.

## Mechanisms

A mechanism extends one of three classes in `frc.lib.bases`:

| Base class | Use it for | Adds | Example |
| --- | --- | --- | --- |
| `MotorSubsystem` | Rollers, feeders | Setpoints, logging, current limits | `Feeder` |
| `ServoMotorSubsystem` | Arms, hoods, elevators | Position checks, homing, stall protection | `IntakeDeploy` |
| `FlywheelMotorSubsystem` | Shooters | Speed checks (`spunUp`) | `Shooter` |

Each mechanism folder has two files. `Hood.java` holds the named setpoints and the subsystem.
`HoodConstants.java` holds the numbers, the motor configuration and the simulation model.

### Setpoints

A `Setpoint` says what the motor should do. You apply it directly or through a command:

```java
Hood.mInstance.applySetpoint(Hood.STOWED);       // now
Hood.mInstance.setpointCommand(Hood.STOWED);     // a command that sets it once
Hood.mInstance.followSetpointCommand(supplier);  // a command that updates it every loop
```

| Factory method | Motor does |
| --- | --- |
| `withNeutralSetpoint()` | Nothing |
| `withVoltageSetpoint(volts)` | Runs at a voltage |
| `withPositionSetpoint(angle)` | Goes to a position |
| `withMotionMagicSetpoint(angle)` | Goes to a position with smooth acceleration |
| `withVelocitySetpoint(speed)` | Holds a speed |
| `withMotionMagicVelocitySetpoint(speed)` | Ramps to a speed, then holds it |

### Motor controllers

| Controller | Real | Simulated |
| --- | --- | --- |
| SPARK MAX | `MotorIOSparkMax` | `MotorIOSparkMaxSim` |
| TalonFX (Kraken, Falcon) | `MotorIOTalonFX` | `MotorIOTalonFXSim` |
| TalonSRX | `MotorIOTalonSRX` | None |

### Homing

A mechanism without an absolute encoder can find zero by pushing gently into a hard stop. Pass a
`ServoHomingConfig` to `ServoMotorSubsystem`, as `IntakeDeploy` does.

## One shared instance of each subsystem

Subsystems are reached through a static field, such as `Drive.mInstance`. This has two effects:

- **Load order matters.** `Constants` must load before any subsystem, or CAN IDs can be null. The robot
  does this already. A test has to touch `Constants` first; see `HoodSimTest`.
- **Tests would affect each other,** so `build.gradle` runs each test class in its own process.

## Driving and position

- **`Drive`** runs four TalonFX swerve modules and a NavX gyro. Module settings are in `TunerConstants`,
  and robot size, mass and limits are in `DriveConstants`.
- **`RobotState`** combines wheel movement, gyro and cameras into one estimated position. It also works
  out the shot (hood angle, flywheel speed, heading).
- **`Vision`** reads the cameras and rejects bad measurements. `VisionFilter` decides how far to trust
  each one. Cameras are described in `VisionConstants.Cameras` and created in `RobotContainer`.

Positions are always written for the **blue** alliance. `AllianceFlipping.apply(...)` converts them when
we are red.

### The vision folder

| In `subsystems/vision` | What it holds |
| --- | --- |
| `Vision`, `VisionConstants` | The subsystem that uses AprilTags, and every camera setting |
| `camera/` | What a camera is: lens, mounting, and cropping its image around the tags |
| `io/` | Reading AprilTags from a Limelight, PhotonVision or the simulation |
| `filter/` | Which measurements are used: `VisionFilter` for position, `HeadingResetter` for the angle |
| `objectdetection/` | The optional camera that finds fuel |

### Resetting the angle from the cameras

The gyro drifts, and it starts wrong if the robot was placed crooked. `HeadingResetter` corrects the
angle from the cameras, without changing the position, only when all of this is true:

- **The frames are really good:** at least 2 tags within 3 m (PhotonVision) or 4 m (Limelight), while the robot is flat and not moving or turning fast.
- **They agree:** at least 10 good frames in the last second, all within 2° of their average.
- **It is worth it:** we are at least 2° off (1° while disabled), and the last reset was over 5 s ago.

The numbers are in `VisionConstants.HeadingReset`. There are two switches under `Overrides`:

- **Auto Heading Reset** does it automatically, and starts on. A camera whose mounting angle is wrong
  makes our angle wrong too, so measure the mounting. To check it, turn the switch off, line the robot
  up with the field, reset the gyro, and see that `Vision/HeadingReset/ErrorDegrees` is about 0. If it
  isn't, set `AUTOMATIC_ON_ROBOT` to `false` until it is fixed.
- **Reset Heading From Vision** does it once, now, even for a small error. It still needs good frames.

`Vision/HeadingReset/Status` and `RejectReasons` log why it did or didn't happen, even when automatic
is off.

### Camera positions in AdvantageScope

Every camera in `VisionConstants.Cameras` is copied to `ascope_assets/Robot_Rebuilt/config.json` when the
code is compiled, mounted or not. Don't edit `cameras` in that file by hand. Commit the file when it
changes, and restart AdvantageScope to load it. Then right-click the 3D field to look through a camera.

`Vision/CameraPoses` logs where the mounted cameras are on the field. Add it to the 3D field to check
their direction.

### Finding fuel with a camera

`ObjectDetection` is an optional PhotonVision camera that finds fuel on the floor. It is on in
simulation, where it sees the fuel from `FuelSim`. It is off on the robot, which doesn't have the camera
yet. To use it there:

1. Set `FuelDetection.ON_ROBOT` to `true` in `VisionConstants`.
2. Make a PhotonVision pipeline that detects fuel. Copy its camera name, pipeline index
   and class ID to `Cameras.FUEL`, and measure its mounting.

`RobotContainer.getObjectDetection()` is empty when it is off. Otherwise use `getFuel()` or
`getClosestFuel(point)`, which give field positions. No command uses them yet. To see them in
AdvantageScope, add these from `ObjectDetection/FuelCamera/` to the 3D field:

- `FuelPositions`: where each fuel is.
- `CameraToFuel`: a line from the camera to each fuel, in field positions. As a **Trajectory** it
  starts at the camera. As a **Vision Target** on the robot it starts above the robot's center.

The dashboard's field gets the lines too, as `FuelTrajectory`.

Positions assume the fuel is on the floor, so fuel in the air shows up in the wrong place.

## Autonomous

An auto is a start position followed by parts. Each part is an `AutoAction`:

```java
AutoAction.named("Intake Depot")
    .driveTo(DEPOT_APPROACH)
    .whileDriving(SuperStructure.mInstance::intakeCommand)
    .atTarget(() -> creepWhileIntaking(0.5, 1.5), 1.5)
    .timeout(8.0)
    .build();
```

- `frc.lib.auto` builds the routine, and knows nothing about the game.
- `RebuiltAutos` lists this year's start positions and actions.
- `RebuiltDriveAdapter` connects it to our drivetrain. PathPlanner finds a path around the obstacles in
  `navgrid.json`, which `tools/generate_navgrid.py` creates.

### Stopping accurately at a pose

`DriveToPose` in `frc.lib.drive` pathfinds while far away. For about the last 0.5 m it drives straight
at the target with profiled PID (`PoseAligner`), starting from the robot's current speed so it doesn't
stop in between. If the robot is too fast to brake in 0.5 m, it switches earlier, at most 1 m away.
Inside the switch distance it skips the pathfinder.

- `RebuiltDriveAdapter.driveToInZone(pose)` makes one for this robot. `driveTo` in autos uses it.
- The straight part doesn't avoid obstacles, so pick targets with a clear last 0.5 m.
- If the robot is blocked, it gives up shortly after it should have arrived, so the auto carries on.
- Defaults are in `DriveConstants.DRIVE_TO_POSE`; tune them under `TunableNumbers/DriveToPose/`. A
  change is used the next time the command starts.
- Logs are under `DriveToPose/`: `Target`, `Setpoint`, `Phase`, `DistanceLeft`, `HeadingErrorDegrees`
  and `EndReason`.

## Protection and diagnosis

- **Power:** `PowerManager` lowers current limits when the battery is about to drop too low. Mechanisms
  with a low `PowerPriority` are cut first. The drive is `LOW` and the shooter is `CRITICAL`.
- **CAN:** `CanHealth` reports disconnected devices and where the wire is probably broken. It needs the
  real wiring order in `CanTopology`.
- **Self test:** `SelfTest` runs every mechanism in the pit.

## Dashboard

The Elastic layout is `src/main/deploy/elastic-layout.json`. In Elastic, connected to the robot, use
**File > Load Layout From Robot**. After changing it in Elastic, export it over that file, or the
change stays on one laptop. `ElasticLayoutTest` fails if the layout shows something the code no
longer publishes.

The reusable parts are in `frc.lib.dashboard`:

- **`DashboardSwitch`**: an on/off switch that can warn while it is on, or act as a button.
- **`CoastSwitch`**: the `Coast` switch lets people move the disabled robot by hand. It turns off by
  itself when the robot is enabled. Mechanisms can fall when it is on. Every `MotorSubsystem` follows
  it; the drive follows it with a `CoastSwitch.Listener`.
- **`VisionDashboard`** and **`Countdown`**: camera status, and time left with a rumble pulse.

Every `MotorSubsystem` also gets `Mechanisms/<name>/` without extra code: a Disable switch,
Connected, Temperature (warns at 70 C) and, with position or speed control, At Target. Shooting
waits for the hood and shooter, so with either of them disabled the robot won't feed.

## Tuning and logs

- A **`TunableNumber`** can be changed from the dashboard while the robot runs, under
  `SmartDashboard/TunableNumbers`. Changes are lost on restart, so copy good values into the code.
- To tune a mechanism's PID this way, pass `true` for `tuningMode` in its constructor.
- **Camera performance** is logged under `Vision/<camera name>/`: `Fps`, `LatencyMs` (without the
  network), `CpuUsagePercent` and `CpuTempCelsius`. A value the camera doesn't report is `NaN`.
- Open logs in **AdvantageScope**. The [model README](../ascope_assets/Robot_Rebuilt/README.md) explains
  the 3D view.

## Tests

| Kind | Example | Checks |
| --- | --- | --- |
| Logic | `HubShiftTrackerTest` | Inputs give the right answer |
| Simulation | `HoodSimTest` | A real subsystem reaches its target in simulation |

Write logic as a method that takes everything it needs as parameters, like `HubShiftTracker.compute`.
That makes it easy to test.

## Known problems

Found by reading the code.

| Problem | Where |
| --- | --- |
| Hub shots from beyond about 3.75 m ask for more hood angle than its 36° limit, so the feeder never starts | `hubSolutions.csv`, `HoodConstants` |
| The CAN wiring order is a placeholder, so CAN fault locations can be wrong | `CanTopology` |
| `lib` imports from `robot` | `accelLimitsLib`, `AllianceFlipping` |
| `FuelSim` is in `lib` but only simulates the 2026 game | `frc.lib.sim` |
| Intake rollers use a TalonSRX but are listed as `SPARK_MAX`, and have no physics simulation | `Ports`, `IntakeRollers` |
| Robot inertia and wheel friction don't match between the two files | `DriveConstants`, `pathplanner/settings.json` |
| Several robot measurements are still marked `TODO` | `DriveConstants`, `VisionConstants` |
| Not used by the robot | `accelLimitsLib`, `SwerveUtils`, `Leds`, `shootingSolutions.csv`; the `shootCloseButton`, `fetchManualButton` and `xLockOverride` buttons |
