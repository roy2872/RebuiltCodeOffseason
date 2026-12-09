package frc.robot.subsystems.intakedeploy;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import frc.lib.bases.ServoMotorSubsystem.ServoHomingConfig;
import frc.lib.bases.ServoMotorSubsystem.StallProtectionConfig;
import frc.lib.io.MotorIOSparkMax;
import frc.lib.io.MotorIOSparkMaxSim;
import frc.lib.io.MotorIOSparkMax.MotorIOSparkMaxConfig;
import frc.lib.sim.ServoMechanismSim;
import frc.lib.sim.ServoMechanismSim.ServoMechanismSimConstants;
import frc.lib.util.ControlGains.PidGains;
import frc.robot.Constants;
import frc.robot.canbus.Ports;

public class IntakeDeployConstants {

  // Absolute encoder zero offset (in mechanism rotations or degrees depending on factor)
  // public static final double ABSOLUTE_ENCODER_OFFSET = 0.0; // TODO: Measure with deploy at hard stop/stowed
  // public static final boolean ABSOLUTE_ENCODER_INVERTED = false;

  // Strong-typed angle, voltage, and time units
  public static final Angle INTAKE_DEPLOYED_ANGLE = Rotations.of(19.5);
  public static final Angle INTAKE_PARTIAL_IN_ANGLE = Rotations.of(5.0);
  public static final Angle INTAKE_STOWED_ANGLE = Rotations.of(0);
  public static final Angle INTAKE_ANGLE_TOLERANCE = Rotations.of(0.1);

  // Soft limits sit just inside the mechanical stops, past the setpoints so they never block them.
  // They are encoder based, so they only help while the zero is right; stall protection covers drift.
  public static final Angle INTAKE_FORWARD_SOFT_LIMIT = Rotations.of(19.7); // TODO: just short of the forward stop
  public static final Angle INTAKE_REVERSE_SOFT_LIMIT = Rotations.of(-0.2);

  // 3D visualization. Points are in the robot frame (meters, origin on the floor at robot center)
  // with the intake stowed, which must be the pose the intake is exported in from CAD.
  // Slide travel from stowed to deployed: forward and slightly down along the slope
  public static final Translation3d VISUALIZATION_TRAVEL = new Translation3d(0.26, 0.0, -0.062);
  public static final Distance VISUALIZATION_DEPLOYED_EXTENSION = Meters.of(VISUALIZATION_TRAVEL.getNorm());
  public static final Distance VISUALIZATION_EXTENSION_PER_ROTATION =
      VISUALIZATION_DEPLOYED_EXTENSION.div(INTAKE_DEPLOYED_ANGLE.in(Rotations));
  public static final Translation3d VISUALIZATION_DIRECTION = VISUALIZATION_TRAVEL;
  public static final Translation3d VISUALIZATION_BASE = new Translation3d(0.25, 0.0, 0.15); // TODO: measure from CAD (sim side view only)
  public static final Translation3d VISUALIZATION_TIP = new Translation3d(0.40, 0.0, 0.15); // TODO: measure from CAD (sim side view only)

  public static final int INTAKE_MOTOR_ID = Ports.INTAKE_DEPLOY.id;

  // Conversion ratio (mechanism rotations / motor rotations)
  public static final double GEAR_RATIO = 1;

  public static final ArmFeedforward INTAKE_FF =
      switch (Constants.currentMode) {
        case REAL, REPLAY -> new ArmFeedforward(0.0, 0.0, 0.0);
        case SIM -> new ArmFeedforward(0.0, 0.0, 0.0);
      };

  protected static final PidGains INTAKE_PID =
      switch (Constants.currentMode) {
        case REAL, REPLAY -> new PidGains(0.3, 0.0, 0.0);
        case SIM -> new PidGains(0.1, 0.0, 0.0);
      };

  /**
   * Generates the configuration for the Spark Max hardware controller.
   */
  public static SparkMaxConfig getSparkConfig() {
    SparkMaxConfig config = new SparkMaxConfig();

    config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(40)
        .secondaryCurrentLimit(50)
        .inverted(false);

    // // 1. Configure Absolute Encoder Settings
    // config.absoluteEncoder
    //     .positionConversionFactor(360.0) // Convert native rotations (0.0 to 1.0) directly to degrees
    //     .velocityConversionFactor(360.0 / 60.0) // RPM to Degrees per second
    //     .zeroOffset(ABSOLUTE_ENCODER_OFFSET)
    //     .inverted(ABSOLUTE_ENCODER_INVERTED);

    // 2. Direct Closed-Loop Control to use the Absolute Encoder
    config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder) // Overrides default internal motor encoder
        .pid(INTAKE_PID.kP, INTAKE_PID.kI, INTAKE_PID.kD, ClosedLoopSlot.kSlot0)
        .pid(INTAKE_PID.kP, INTAKE_PID.kI, INTAKE_PID.kD, ClosedLoopSlot.kSlot1)
        .pid(INTAKE_PID.kP, INTAKE_PID.kI, INTAKE_PID.kD, ClosedLoopSlot.kSlot2)
        .pid(INTAKE_PID.kP, INTAKE_PID.kI, INTAKE_PID.kD, ClosedLoopSlot.kSlot3);

    config.closedLoop.maxMotion
        .cruiseVelocity(7000)
        .maxAcceleration(6000)
        .allowedProfileError(20);

    // Encoder units are rotations (no conversion factor). Homing and force homing turn these off.
    config.softLimit
        .forwardSoftLimitEnabled(true)
        .forwardSoftLimit(INTAKE_FORWARD_SOFT_LIMIT.in(Rotations))
        .reverseSoftLimitEnabled(true)
        .reverseSoftLimit(INTAKE_REVERSE_SOFT_LIMIT.in(Rotations));

    return config;
  }

  public static MotorIOSparkMaxConfig getIOConfig() {
    MotorIOSparkMaxConfig ioConfig = new MotorIOSparkMaxConfig();
    ioConfig.mainID = Ports.INTAKE_DEPLOY.id;
    ioConfig.mainConfig = getSparkConfig();
    ioConfig.unit = Rotations;
    return ioConfig;
  }

  public static MotorIOSparkMax getMotorIO() {
    // Replay uses the real IO too: its inputs are overwritten from the log
    if (Constants.currentMode != Constants.Mode.SIM)
      return new MotorIOSparkMax(getIOConfig());
    else 
      return new MotorIOSparkMaxSim(getIOConfig(), new ServoMechanismSim(getSimConstants()));
  }

  public static ServoMechanismSimConstants getSimConstants() {
    ServoMechanismSimConstants config = new ServoMechanismSimConstants();
    config.gearing = GEAR_RATIO;
    config.maxAngle = INTAKE_DEPLOYED_ANGLE;
    config.minAngle = INTAKE_STOWED_ANGLE;
    config.momentOfInertia = 0.0005; // Sim only. Measured at the motor (gearing 1), so it must be small
    config.motor = DCMotor.getNEO(1);
    config.simulateGravity = false;
    config.startingAngle = INTAKE_STOWED_ANGLE;
    return config;
  }

  public static ServoHomingConfig getServoHomingConfig() {
    ServoHomingConfig config = new ServoHomingConfig();
    config.kHomePosition = INTAKE_STOWED_ANGLE;
    config.kHomingTimeout = Seconds.of(1.5);
    config.kHomingVoltage = Units.Volt.of(-4);
    // A NEO at 4 V draws ~35 A stalled and only a few amps moving freely
    config.kHomedCurrent = Amps.of(15);
    config.kSetHomedVelocity = RotationsPerSecond.of(0.5);
    config.kStallTime = Seconds.of(0.15);
    config.kSpinUpTime = Seconds.of(0.15);
    // ~2.8 cm of rack. Farther off is a jam, not the stop; force home fixes bigger drift
    config.kMaxHomingError = Rotations.of(2.0);
    return config;
  }

  /** Stops the motor pushing into the forward stop (or a jam) when the encoder has drifted. */
  public static StallProtectionConfig getStallProtectionConfig() {
    StallProtectionConfig config = new StallProtectionConfig();
    config.kStallCurrent = Amps.of(20);
    config.kStallVelocity = RotationsPerSecond.of(0.5);
    config.kStallTime = Seconds.of(0.25);
    return config;
  }
}