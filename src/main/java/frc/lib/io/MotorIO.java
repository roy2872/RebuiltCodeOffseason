package frc.lib.io;

import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.AngularVelocityUnit;
import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.DimensionlessUnit;
import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.Unit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.*;
import frc.lib.can.CanDeviceRegistry;
import java.util.function.UnaryOperator;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

/**
 * Abstract class used to control a main motor and any number of followers for a mechanism. * @param
 * <C> The configuration object type specific to the motor controller vendor (e.g.,
 * TalonFXConfiguration or SparkMaxConfig).
 */
public abstract class MotorIO<C> {
  public final AngleUnit unitType;
  public final TimeUnit time;
  protected final InputsAutoLogged inputs;
  protected final InputsAutoLogged[] followerInputs;
  // Use a wildcard to decouple Setpoint initialization from strict configuration binding details
  private Setpoint<?> setpoint = Setpoint.withNeutralSetpoint();
  private boolean enabled = true;

  /** Updates MotorIO's inputs with values from the motor. */
  public abstract void updateInputs();

  /**
   * Set's the mechanism's current location as a given position.
   *
   * @param mechanismPosition the mechanism's position to set location as.
   */
  public abstract void setCurrentPosition(Angle mechanismPosition);

  /** Set's the mechanism's current location as zero. */
  public abstract void zeroSensors();

  /**
   * Sets the motor to brake or coast.
   *
   * @param wantsBrake Whether to brake or coast. True is brake, false is coast.
   */
  public abstract void setNeutralBrake(boolean wantsBrake);

  /**
   * Makes every motor coast for now, or puts each back to the neutral mode it was configured with.
   * Changes nothing else and isn't saved on the motor, so a power cycle also undoes it.
   *
   * @param coast true to coast, false to go back
   */
  public abstract void setCoastOverride(boolean coast);

  /** Gets the active device configurations tracker. */
  public abstract C getMotorIOConfig();

  /** Gets whether or not the config is applied successfully to the motor */
  public abstract boolean getConfigFailed();

  /**
   * Sets whether to enable or disable soft limits.
   *
   * @param enable Whether to enable or disable soft limits. True is enable, false is disable.
   */
  public abstract void useSoftLimits(boolean enable);

  /** Sets the motor to be idle. Should not be called directly, only applied through Setpoints. */
  protected abstract void setNeutralSetpoint();

  /**
   * Sets the motor to be coasting. Should not be called directly, only applied through Setpoints.
   */
  protected abstract void setCoastSetpoint();

  /**
   * Sets the motor to run at at given voltage. Should not be called directly, only applied through
   * Setpoints.
   *
   * @param voltage Voltage to run at.
   */
  protected abstract void setVoltageSetpoint(Voltage voltage);

  /**
   * Sets the motor to use motion magic/smart motion control to go to a given position. Should not
   * be called directly, only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   * @param slot The PID slot to assign
   */
  protected abstract void setMotionMagicSetpoint(Angle mechanismPosition, int slot);

  /**
   * Sets the motor to use motion magic/smart motion control to go to a given position. Should not
   * be called directly, only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   */
  protected abstract void setMotionMagicSetpoint(Angle mechanismPosition);

  /**
   * Sets the motor to go to a given velocity. Should not be called directly, only applied through
   * Setpoints.
   *
   * @param mechanismVelocity Mechanism velocity to go to.
   * @param slot The PID slot to assign
   */
  protected abstract void setVelocitySetpoint(AngularVelocity mechanismVelocity, int slot);

  /**
   * Sets the motor to go to a given velocity. Should not be called directly, only applied through
   * Setpoints. DEFAULTS TO SLOT 1
   *
   * @param mechanismVelocity Mechanism velocity to go to.
   */
  protected abstract void setVelocitySetpoint(AngularVelocity mechanismVelocity);

  /**
   * Sets the motor to go to a given velocity, ramping there with a motion profile (MAXMotion on
   * SPARKs) instead of jumping straight to it. Should not be called directly, only applied through
   * Setpoints. MotorIOs without profiled velocity control fall back to plain velocity control.
   *
   * @param mechanismVelocity Mechanism velocity to go to.
   * @param slot The PID slot to assign
   */
  protected void setMotionMagicVelocitySetpoint(AngularVelocity mechanismVelocity, int slot) {
    setVelocitySetpoint(mechanismVelocity, slot);
  }

  /** Same as {@link #setMotionMagicVelocitySetpoint(AngularVelocity, int)}. DEFAULTS TO SLOT 1 */
  protected void setMotionMagicVelocitySetpoint(AngularVelocity mechanismVelocity) {
    setMotionMagicVelocitySetpoint(mechanismVelocity, 1);
  }

  /**
   * Sets the motor to run at a percentage of it's max voltage. Should not be called directly, only
   * applied through Setpoints.
   *
   * @param percent Percentage of max voltage to run at.
   */
  protected abstract void setDutyCycleSetpoint(Dimensionless percent);

  /**
   * Sets the motor to use PID control to go to a given position. Should not be called directly,
   * only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   * @param slot The PID slot to assign
   */
  protected abstract void setPositionSetpoint(Angle mechanismPosition, int slot);

  /**
   * Sets the motor to use PID control to go to a given position. Should not be called directly,
   * only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   */
  protected abstract void setPositionSetpoint(Angle mechanismPosition);

  /**
   * Changes the current limit of the main motor and all followers at runtime, without touching any
   * other configuration (PID gains etc.). Used by the PowerManager, so it must be cheap and
   * non-blocking.
   *
   * @param perMotorLimit Limit for each motor.
   */
  public abstract void setSupplyCurrentLimit(Current perMotorLimit);

  public abstract void setMainConfig(C configuration);

  public abstract void changeMainConfig(UnaryOperator<C> configChanger);

  public abstract void changeFollowerConfig(UnaryOperator<C> configChanger);

  /** Closed loop gains of one PID slot, in the motor controller's own units. */
  public record Gains(double kP, double kI, double kD, double kV, double kS, double kG) {
    public static final Gains ZERO = new Gains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  }

  /**
   * Reads the gains currently configured on the main motor. Used as the starting values for tuning.
   * MotorIOs that don't support live tuning return zeros.
   */
  public Gains getGains(int slot) {
    return Gains.ZERO;
  }

  /**
   * Sends new gains for one slot to the main motor (followers don't run closed loop). Must only
   * change the gains, so follow settings and current limits stay. MotorIOs that don't support live
   * tuning ignore this.
   */
  public void setGains(int slot, Gains gains) {}

  /**
   * Applies a Setpoint to the MotorIO.
   *
   * @param setpointToApply
   */
  @SuppressWarnings("unchecked")
  public final void applySetpoint(Setpoint<C> setpointToApply) {
    setpoint = setpointToApply;
    if (enabled) {
      setpointToApply.apply(this);
    }
  }

  @SuppressWarnings("unchecked")
  public final void enable() {
    enabled = true;
    ((Setpoint<C>) setpoint).apply(this);
  }

  @SuppressWarnings("unchecked")
  public final void disable() {
    enabled = false;
    ((Setpoint<C>) Setpoint.withNeutralSetpoint()).apply(this);
  }

  public abstract void disabledPeriodic();

  /**
   * Gets whether this MotorIO is enabled.
   *
   * @return True if enabled, false if disabled.
   */
  public boolean getEnabled() {
    return enabled;
  }

  /**
   * Constructs a MotorIO with no follower motors.
   *
   * @param unit Units to measure.
   * @param time Time units to measure.
   */
  protected MotorIO(AngleUnit unit, TimeUnit time) {
    this(unit, time, 0);
  }

  /**
   * Constructs a MotorIO with a given number of follower motors.
   *
   * @param unit Units to measure in.
   * @param time Time units to measure.
   * @param numFollowers The number of follower motors.
   */
  protected MotorIO(AngleUnit unit, TimeUnit time, int numFollowers) {
    this.unitType = unit;
    this.time = time;
    inputs = new InputsAutoLogged();
    followerInputs = new InputsAutoLogged[numFollowers];

    for (int i = 0; i < numFollowers; i++) {
      followerInputs[i] = new InputsAutoLogged();
    }
  }

  /**
   * Tells the CAN health monitor where to read whether these motors are connected. Call from the
   * constructor of IOs on CAN.
   *
   * @param bus CAN bus name, as Phoenix names it ("rio" for the roboRIO's bus).
   * @param mainID CAN ID of the main motor.
   * @param followerIDs CAN IDs of the followers, in the same order as the follower inputs.
   * @param followerBuses CAN bus of each follower, or null when they share the main's bus.
   */
  protected final void registerCanDevices(
      String bus, int mainID, int[] followerIDs, String[] followerBuses) {
    CanDeviceRegistry.register(bus, mainID, () -> inputs.connected);
    for (int i = 0; i < followerIDs.length; i++) {
      InputsAutoLogged followerInput = followerInputs[i];
      String followerBus =
          followerBuses != null && i < followerBuses.length ? followerBuses[i] : bus;
      CanDeviceRegistry.register(followerBus, followerIDs[i], () -> followerInput.connected);
    }
  }

  /** Logs the motor sensor values using AdvantageKit after they have been refreshed. */
  public final void logInputs(String key) {
    Logger.processInputs(key, inputs);
    for (int i = 0; i < followerInputs.length; i++) {
      Logger.processInputs(key + "/Followers/" + i, followerInputs[i]);
    }
  }

  /**
   * Gets the last read velocity of the main motor.
   *
   * @return Velocity of mechanism.
   */
  public AngularVelocity getVelocity() {
    return inputs.velocity;
  }

  /**
   * Gets the last read position of the main motor.
   *
   * @return Position of mechanism.
   */
  public Angle getPosition() {
    return inputs.position;
  }

  /**
   * Gets the last read stator current of the main motor.
   *
   * @return Stator current.
   */
  public Current getStatorCurrent() {
    return inputs.statorCurrent;
  }

  /**
   * Gets the last read supply current of the main motor.
   *
   * @return Supply current.
   */
  public Current getSupplyCurrent() {
    return inputs.supplyCurrent;
  }

  /**
   * Gets the number of motors in this mechanism, main included.
   *
   * @return Main plus followers.
   */
  public int getMotorCount() {
    return 1 + followerInputs.length;
  }

  /**
   * Gets the last read supply current of the main motor and all followers combined.
   *
   * @return Total supply current.
   */
  public Current getTotalSupplyCurrent() {
    double amps = Math.abs(inputs.supplyCurrent.in(Units.Amps));
    for (InputsAutoLogged followerInput : followerInputs) {
      amps += Math.abs(followerInput.supplyCurrent.in(Units.Amps));
    }
    return Units.Amps.of(amps);
  }

  /** Whether the main motor and all followers answered on CAN this loop. */
  public boolean allMotorsConnected() {
    boolean connected = inputs.connected;
    for (InputsAutoLogged followerInput : followerInputs) {
      connected &= followerInput.connected;
    }
    return connected;
  }

  /** The hottest motor's temperature, or NaN if none reports one (such as in simulation). */
  public double getHottestCelsius() {
    double hottest = connectedCelsius(inputs);
    for (InputsAutoLogged followerInput : followerInputs) {
      double celsius = connectedCelsius(followerInput);
      hottest = Double.isNaN(hottest) ? celsius : Math.max(hottest, orElse(celsius, hottest));
    }
    return hottest;
  }

  /** NaN when disconnected (the last value is old) or never read (0 K). */
  private static double connectedCelsius(Inputs motor) {
    return motor.connected && motor.motorTemperature.in(Units.Kelvin) > 0.0
        ? motor.motorTemperature.in(Units.Celsius)
        : Double.NaN;
  }

  private static double orElse(double value, double fallback) {
    return Double.isNaN(value) ? fallback : value;
  }

  /**
   * Gets the last read output voltage of the main motor.
   *
   * @return Output voltage.
   */
  public Voltage getMotorVoltage() {
    return inputs.motorVoltage;
  }

  /**
   * Gets the last applied setpoint of the MotorIO.
   *
   * @return Last applied Setpoint.
   */
  public Setpoint<?> getSetpoint() {
    return setpoint;
  }

  /**
   * Gets the unit of {@link Setpoint#baseUnits} for the current setpoint. These are the same base
   * units AdvantageKit logs the Inputs in (rad, rad/s, V), so the two can be graphed together.
   *
   * @return Unit of the setpoint's base units, or null when idle.
   */
  public Unit getSetpointBaseUnit() {
    return switch (getSetpoint().mode) {
      case POSITIONPID, MOTIONMAGIC -> BaseUnits.AngleUnit;
      case VELOCITY, MOTIONMAGIC_VELOCITY -> BaseUnits.AngleUnit.per(Units.Second);
      case VOLTAGE -> BaseUnits.VoltageUnit;
      case DUTY_CYCLE -> Units.Value;
      default -> null;
    };
  }

  /**
   * Gets the current setpoint value of the MotorIO using units of the MotorIO.
   *
   * @return Setpoint in mechanism units.
   */
  public double getSetpointDoubleInUnits() {
    Setpoint<?> currentSetpoint = getSetpoint();
    switch (currentSetpoint.mode) {
      case POSITIONPID:
      case MOTIONMAGIC:
        AngleUnit positionUnit = unitType;
        return positionUnit.ofBaseUnits(currentSetpoint.baseUnits).in(positionUnit);
      case VELOCITY:
      case MOTIONMAGIC_VELOCITY:
        AngularVelocityUnit velocityUnit = unitType.per(time);
        return velocityUnit.ofBaseUnits(currentSetpoint.baseUnits).in(velocityUnit);
      case VOLTAGE:
        VoltageUnit voltageUnit = Units.Volts;
        return voltageUnit.ofBaseUnits(currentSetpoint.baseUnits).in(voltageUnit);
      case DUTY_CYCLE:
        DimensionlessUnit percentUnit = Units.Percent;
        return percentUnit.ofBaseUnits(currentSetpoint.baseUnits).in(percentUnit);
      case IDLE:
      default:
        return currentSetpoint.baseUnits;
    }
  }

  @AutoLog
  public static class Inputs {
    /** Whether the motor controller answered on CAN this loop. Read by the CAN health monitor. */
    public boolean connected = true;

    public AngularVelocity velocity = BaseUnits.AngleUnit.of(0.0).per(Units.Second);
    public Angle position = BaseUnits.AngleUnit.of(0.0);
    public Current statorCurrent = BaseUnits.CurrentUnit.of(0.0);
    public Current supplyCurrent = BaseUnits.CurrentUnit.of(0.0);
    public Voltage motorVoltage = BaseUnits.VoltageUnit.of(0.0);
    public Voltage pidVoltage = BaseUnits.VoltageUnit.of(0.0);
    public Temperature motorTemperature = BaseUnits.TemperatureUnit.of(0.0);
    public AngularAcceleration acceleration =
        BaseUnits.AngleUnit.of(0.0).per(Units.Seconds).per(Units.Seconds);
  }

  public enum Mode {
    IDLE,
    VOLTAGE,
    MOTIONMAGIC,
    VELOCITY,
    MOTIONMAGIC_VELOCITY,
    DUTY_CYCLE,
    POSITIONPID;

    public boolean isPositionControl() {
      return switch (this) {
        case MOTIONMAGIC, POSITIONPID -> true;
        default -> false;
      };
    }

    public boolean isVelocityControl() {
      return switch (this) {
        case VELOCITY, MOTIONMAGIC_VELOCITY -> true;
        default -> false;
      };
    }

    public boolean isNeutralControl() {
      return switch (this) {
        case IDLE -> true;
        default -> false;
      };
    }

    public boolean isVoltageControl() {
      return switch (this) {
        case VOLTAGE, DUTY_CYCLE -> true;
        default -> false;
      };
    }
  }

  /** Setpoint bound to a specific hardware configuration track. */
  public static class Setpoint<C> {

    @SuppressWarnings("rawtypes")
    public static final Setpoint COAST =
        new Setpoint<>(
            io -> {
              io.setCoastSetpoint();
              return io;
            },
            Mode.IDLE,
            0.0);

    @SuppressWarnings("rawtypes")
    public static final Setpoint NEUTRAL =
        new Setpoint<>(
            io -> {
              io.setNeutralSetpoint();
              return io;
            },
            Mode.IDLE,
            0);

    private final UnaryOperator<MotorIO<C>> applier;
    public final Mode mode;
    public final double baseUnits;

    private Setpoint(UnaryOperator<MotorIO<C>> applier, Mode mode, double baseUnits) {
      this.applier = applier;
      this.mode = mode;
      this.baseUnits = baseUnits;
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withCustomSetpoint(
        UnaryOperator<MotorIO<C>> applier, Mode mode, double baseUnits) {
      return new Setpoint<>(applier, mode, baseUnits);
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withMotionMagicSetpoint(Angle motionMagicSetpoint) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setMotionMagicSetpoint(motionMagicSetpoint);
            return io;
          };
      return new Setpoint<>(applier, Mode.MOTIONMAGIC, motionMagicSetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withPositionSetpoint(Angle positionSetpoint) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setPositionSetpoint(positionSetpoint);
            return io;
          };
      return new Setpoint<>(applier, Mode.POSITIONPID, positionSetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withVelocitySetpoint(AngularVelocity velocitySetpoint) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setVelocitySetpoint(velocitySetpoint);
            return io;
          };
      return new Setpoint<>(applier, Mode.VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withMotionMagicVelocitySetpoint(
        AngularVelocity velocitySetpoint) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setMotionMagicVelocitySetpoint(velocitySetpoint);
            return io;
          };
      return new Setpoint<>(
          applier, Mode.MOTIONMAGIC_VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withMotionMagicVelocitySetpoint(
        AngularVelocity velocitySetpoint, int slot) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setMotionMagicVelocitySetpoint(velocitySetpoint, slot);
            return io;
          };
      return new Setpoint<>(
          applier, Mode.MOTIONMAGIC_VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withVoltageSetpoint(Voltage voltage) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setVoltageSetpoint(voltage);
            return io;
          };
      return new Setpoint<>(applier, Mode.VOLTAGE, voltage.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withMotionMagicSetpoint(Angle motionMagicSetpoint, int slot) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setMotionMagicSetpoint(motionMagicSetpoint, slot);
            return io;
          };
      return new Setpoint<>(applier, Mode.MOTIONMAGIC, motionMagicSetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withPositionSetpoint(Angle positionSetpoint, int slot) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setPositionSetpoint(positionSetpoint, slot);
            return io;
          };
      return new Setpoint<>(applier, Mode.POSITIONPID, positionSetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withVelocitySetpoint(AngularVelocity velocitySetpoint, int slot) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setVelocitySetpoint(velocitySetpoint, slot);
            return io;
          };
      return new Setpoint<>(applier, Mode.VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withDutyCycleSetpoint(Dimensionless percent) {
      UnaryOperator<MotorIO<C>> applier =
          (MotorIO<C> io) -> {
            io.setDutyCycleSetpoint(percent);
            return io;
          };
      return new Setpoint<>(applier, Mode.DUTY_CYCLE, percent.baseUnitMagnitude());
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withNeutralSetpoint() {
      return NEUTRAL;
    }

    @SuppressWarnings("unchecked")
    public static <C> Setpoint<C> withCoastSetpoint() {
      return COAST;
    }

    public void apply(MotorIO<C> io) {
      applier.apply(io);
    }
  }
}
