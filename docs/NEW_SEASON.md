# Starting a new season

How to turn this code into the base for a new game and robot. Read
[ARCHITECTURE.md](ARCHITECTURE.md) first.

## What to keep

**Keep.** These don't depend on the game:

| Code | Does |
| --- | --- |
| `lib/bases`, `lib/io` | Mechanisms and motor controllers |
| `lib/auto` | Building autos from parts |
| `lib/can`, `lib/util/power` | CAN diagnosis and battery protection |
| `lib/logging`, `lib/visualization` | Logs and 3D view |
| `lib/sim`, except `FuelSim` | Mechanism simulation |
| `robot/subsystems/drive`, `robot/subsystems/vision` | Swerve and cameras. The code stays, the numbers change |

**Keep the structure, replace the contents:**

| Code | Change |
| --- | --- |
| `Ports`, `CanTopology` | The new robot's devices and wiring |
| `Constants` | Field, targets and limits |
| `RobotContainer`, `ControllerInterface` and the controllers | Buttons and cameras |
| `SuperStructure` | Commands for the new mechanisms |
| `RobotState` | Keep the position estimate, remove the hub and shooting code |
| `Drive` | The field used in simulation (`Arena2026Rebuilt`) and the bump code |
| `SelfTest`, `DashboardOverrides`, `RobotVisualization` | The new mechanisms |

**Remove, or keep only as examples.** These are for REBUILT:

- `HubShiftTracker`, `RobotFuelSim`, `FuelSim`
- `RebuiltAutos`, `RebuiltDriveAdapter`, `BumpCrossing`, `BumpCrossCommand`. Copy the PathPlanner parts
  of `RebuiltDriveAdapter` into the new adapter first.
- The hood, shooter, feeder and intake folders
- The shot tables (`*.csv`), `navgrid.json` and the Choreo path in `src/main/deploy`
- The tests for all of the above

## Before kickoff

1. Go through the [known problems](ARCHITECTURE.md#known-problems) and fix the ones in code you are keeping.
2. Tag this version so you can always return to it: `git tag 2026-final`, then
   `git push origin 2026-final`.
3. Create the new repository from this one.
4. Remove the game code one piece at a time, running `.\gradlew.bat test` after each. Remove a feature
   and its tests together.
5. Finish with a robot that only drives and sees AprilTags. This is the foundation.

Do this in the off-season. Then kickoff starts from a base you have already driven.

## When the new season's software is released

1. Install the new WPILib and import the project with its VS Code.
2. Update every vendor library in `vendordeps`. Wait until all of them support the new version.
3. Change the field: the `AprilTagFields` values in `Constants` and `VisionConstants`, and the arena in
   `Drive`. Also check `AUTO_LENGTH_SEC` in `AutoRoutineBuilder`.
4. Update the field measurements in `tools/generate_navgrid.py` and run it.
5. If the control system changes from the roboRIO, check every vendor library, `CanBusId` and the
   `/U/logs` path. `CanBusId` is ready for several CAN buses.

## Setting up the new robot

1. **CAN:** set the device IDs, list them in `Ports`, and list the real wiring order in `CanTopology`.
2. **Swerve:** generate `TunerConstants` with CTRE's Tuner X. Then use `Ports` for its CAN IDs again, as
   the current file does.
3. **Size and mass:** measure them for `DriveConstants`. Copy them to `pathplanner/settings.json` and
   `tools/generate_navgrid.py`.
4. **Cameras:** measure each position for `VisionConstants.Cameras`. Enter the same values in the Limelight's
   settings page.
5. **Test in this order:** wheels off the ground, slow driving, position without cameras, then cameras.

## Adding a mechanism

This example is an arm with one NEO on a SPARK MAX. Every number is a placeholder.

**1. Add the motor** to `Ports`, and put it in the right place in `CanTopology`:

```java
ARM(63, CanBusId.RIO, DeviceType.SPARK_MAX),
```

**2. Create `subsystems/arm/ArmConstants.java`:**

```java
package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Rotations;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import frc.lib.io.MotorIOSparkMax;
import frc.lib.io.MotorIOSparkMax.MotorIOSparkMaxConfig;
import frc.lib.io.MotorIOSparkMaxSim;
import frc.lib.sim.ServoMechanismSim;
import frc.lib.sim.ServoMechanismSim.ServoMechanismSimConstants;
import frc.robot.Constants;
import frc.robot.canbus.Ports;

public class ArmConstants {
  public static final Angle MIN_ANGLE = Degrees.of(0);
  public static final Angle MAX_ANGLE = Degrees.of(90);
  public static final Angle TOLERANCE = Degrees.of(1);
  // Arm rotations per motor rotation
  public static final double GEAR_RATIO = 1.0 / 50.0;

  private static SparkMaxConfig getSparkConfig() {
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(30);
    config
        .encoder
        .positionConversionFactor(GEAR_RATIO)
        .velocityConversionFactor(GEAR_RATIO);
    // Simulation usually needs different gains from the real robot, see HoodConstants
    config.closedLoop.pid(30.0, 0.0, 0.0, ClosedLoopSlot.kSlot0);
    config
        .closedLoop
        .maxMotion
        .cruiseVelocity(RPM.of(30).in(RPM)) // arm RPM
        .maxAcceleration(120); // arm RPM per second
    config
        .softLimit
        .forwardSoftLimit(MAX_ANGLE.in(Rotations))
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(MIN_ANGLE.in(Rotations))
        .reverseSoftLimitEnabled(true);
    return config;
  }

  private static MotorIOSparkMaxConfig getIOConfig() {
    MotorIOSparkMaxConfig config = new MotorIOSparkMaxConfig();
    config.mainID = Ports.ARM.id;
    config.mainConfig = getSparkConfig();
    config.unit = Degrees;
    return config;
  }

  private static ServoMechanismSimConstants getSimConstants() {
    ServoMechanismSimConstants config = new ServoMechanismSimConstants();
    config.motor = DCMotor.getNEO(1);
    config.gearing = 1.0 / GEAR_RATIO;
    config.momentOfInertia = 0.1;
    config.minAngle = MIN_ANGLE;
    config.maxAngle = MAX_ANGLE;
    config.startingAngle = MIN_ANGLE;
    config.simulateGravity = false;
    return config;
  }

  public static MotorIOSparkMax getMotorIO() {
    if (Constants.currentMode == Constants.Mode.SIM) {
      return new MotorIOSparkMaxSim(getIOConfig(), new ServoMechanismSim(getSimConstants()));
    }
    return new MotorIOSparkMax(getIOConfig());
  }
}
```

**3. Create `subsystems/arm/Arm.java`:**

```java
package frc.robot.subsystems.arm;

import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.units.measure.Angle;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOSparkMax;
import frc.lib.util.power.PowerPriority;

public class Arm extends ServoMotorSubsystem<SparkMaxConfig, MotorIOSparkMax> {
  public static final Setpoint<Angle> STOWED =
      Setpoint.withMotionMagicSetpoint(ArmConstants.MIN_ANGLE);
  public static final Setpoint<Angle> RAISED =
      Setpoint.withMotionMagicSetpoint(ArmConstants.MAX_ANGLE);

  public static final Arm mInstance = new Arm();

  private Arm() {
    super(ArmConstants.getMotorIO(), "Arm", ArmConstants.TOLERANCE);
    setCurrentPosition(ArmConstants.MIN_ANGLE); // the arm must start at its lower stop
    enablePowerManagement(PowerPriority.MEDIUM, 10.0, 30.0); // always keeps 10 A, up to 30 A
  }
}
```

**4. Use it:**

- Add `Arm.mInstance` to `LOGGED_SENDABLES` in `Constants`. This also creates it at startup.
- Add its button to `ControllerInterface` and every controller.
- Bind the button in `RobotContainer`:
  `controller.armButton().onTrue(Arm.mInstance.setpointCommand(Arm.RAISED));`
- Put commands that also use other mechanisms in `SuperStructure`.

**5. Test it.** Copy `HoodSimTest`, change the names, and check it reaches both setpoints. Then add a
step to `SelfTest`.

**On the real robot the first time:** use low current limits, check that positive voltage moves it the
right way, check that the angle is right, and only then turn on position control.

## Adding an auto action

Write the action as in [Autonomous](ARCHITECTURE.md#autonomous), with positions for the blue alliance,
and add it to the list in the autos class. It then appears in every `Auto/Part` dropdown.
