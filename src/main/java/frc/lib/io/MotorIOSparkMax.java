package frc.lib.io;

import static edu.wpi.first.units.Units.Minute;
import static edu.wpi.first.units.Units.Rotation;

import com.ctre.phoenix6.signals.MotorAlignmentValue; // Import the target alignment enum type
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.AngularVelocityUnit;
import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Dimensionless;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.can.CanDeviceRegistry;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.function.UnaryOperator;

/** Class used to control a main SparkMax and any number of followers for a real mechanism. */
public class MotorIOSparkMax extends MotorIO<SparkMaxConfig> {
  protected final SparkMax main;
  protected final SparkMax[] followers;
  protected SparkMaxConfig config;
  protected SparkMaxConfig followerConfig;
  private final ControlModeSetter modeSetter;
  private BlockingQueue<Runnable> queue = new LinkedBlockingQueue<>();
  private ThreadPoolExecutor threadPoolExecutor =
      new ThreadPoolExecutor(1, 1, 5, java.util.concurrent.TimeUnit.MILLISECONDS, queue);
  private boolean configFailed = false;
  // Gains each slot was configured with, so tuning starts from them without reading over CAN
  private final Gains[] slotGains;
  // What each motor goes back to after a coast override. Only used on the executor thread.
  private final Map<SparkMax, IdleMode> configuredIdleModes = new HashMap<>();

  public void applyConfig(SparkMax spark, SparkMaxConfig config) {
    threadPoolExecutor.submit(
        () -> {
          for (int i = 0; i < 5; i++) {
            var result =
                spark.configure(
                    config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            if (result == com.revrobotics.REVLibError.kOk) {
              break;
            } else if (i == 4) {
              configFailed = true;
            }
          }
        });
  }

  @Override
  public void updateInputs() {
    updateMotorInputs(inputs, main);

    for (int i = 0; i < followers.length; i++) {
      updateMotorInputs(followerInputs[i], followers[i]);
    }
  }

  /**
   * Updates one Inputs from readings of a SparkMax motor
   *
   * @param inputsToUpdate Inputs to update from reading.
   * @param motor Motor to read from.
   */
  protected void updateMotorInputs(Inputs inputsToUpdate, SparkMax motor) {
    inputsToUpdate.position = Units.Rotations.of(motor.getEncoder().getPosition());
    // Each getter sets the last error, so check right after reads from different status frames
    boolean ok = isReadOk(motor);
    inputsToUpdate.velocity =
        Units.RotationsPerSecond.of(motor.getEncoder().getVelocity() / 60.0); // RPM to RPS
    inputsToUpdate.statorCurrent = Units.Amps.of(motor.getOutputCurrent());
    ok &= isReadOk(motor);
    // SPARK MAX only measures motor current. Battery current is about motor current * duty cycle
    // (power in = power out), so a stalled motor at low output draws far less than it reads.
    inputsToUpdate.supplyCurrent =
        Units.Amps.of(Math.abs(motor.getOutputCurrent() * motor.getAppliedOutput()));
    inputsToUpdate.motorVoltage = Units.Volts.of(motor.getBusVoltage() * motor.getAppliedOutput());
    inputsToUpdate.pidVoltage = Units.Volts.of(motor.getBusVoltage() * motor.getAppliedOutput());
    inputsToUpdate.motorTemperature = Units.Celsius.of(motor.getMotorTemperature());
    ok &= isReadOk(motor);
    inputsToUpdate.acceleration = Units.RotationsPerSecondPerSecond.of(0.0);
    inputsToUpdate.connected = ok;
  }

  /**
   * Whether the last value read from the SPARK was fresh. When its status frames stop arriving (CAN
   * unplugged, no power), REVLib reports a timeout / CAN disconnected error.
   */
  protected boolean isReadOk(SparkMax motor) {
    return motor.getLastError() == REVLibError.kOk;
  }

  @Override
  public void setNeutralSetpoint() {
    main.stopMotor();
  }

  @Override
  public void setCoastSetpoint() {
    main.stopMotor();
  }

  @Override
  protected void setVoltageSetpoint(Voltage voltage) {
    modeSetter.setVoltage(main, voltage);
  }

  @Override
  protected void setDutyCycleSetpoint(Dimensionless percent) {
    modeSetter.setDutyCycle(main, percent);
  }

  @Override
  protected void setMotionMagicSetpoint(Angle mechanismPosition) {
    setMotionMagicSetpoint(mechanismPosition, 0);
  }

  @Override
  protected void setMotionMagicSetpoint(Angle mechanismPosition, int slot) {
    modeSetter.setSmartMotion(main, mechanismPosition, slot);
  }

  @Override
  protected void setVelocitySetpoint(AngularVelocity mechanismVelocity) {
    setVelocitySetpoint(mechanismVelocity, 1);
  }

  @Override
  protected void setVelocitySetpoint(AngularVelocity mechanismVelocity, int slot) {
    modeSetter.setVelocity(main, mechanismVelocity, slot);
  }

  @Override
  protected void setMotionMagicVelocitySetpoint(AngularVelocity mechanismVelocity, int slot) {
    modeSetter.setMAXMotionVelocity(main, mechanismVelocity, slot);
  }

  @Override
  protected void setPositionSetpoint(Angle mechanismPosition) {
    setPositionSetpoint(mechanismPosition, 2);
  }

  @Override
  protected void setPositionSetpoint(Angle mechanismPosition, int slot) {
    modeSetter.setPosition(main, mechanismPosition, slot);
  }

  @Override
  public void setCurrentPosition(Angle mechanismPosition) {
    threadPoolExecutor.submit(
        () -> {
          main.getEncoder().setPosition(mechanismPosition.in(Units.Rotations));
        });
  }

  @Override
  public void zeroSensors() {
    setCurrentPosition(Units.Rotations.of(0.0));
  }

  private void setNeutralMode(
      SparkMax spark, com.revrobotics.spark.config.SparkBaseConfig.IdleMode idleMode) {
    SmartDashboard.putNumber("SPARK MAX IDLE MODE SET!!", Timer.getFPGATimestamp());
    threadPoolExecutor.submit(
        () -> {
          configureIdleMode(spark, idleMode);
        });
  }

  /** Must not reset: that would wipe the gains, the current limits and what followers follow. */
  private static boolean configureIdleMode(SparkMax spark, IdleMode idleMode) {
    SparkMaxConfig idleOnly = new SparkMaxConfig();
    idleOnly.idleMode(idleMode);
    for (int i = 0; i < 5; i++) {
      if (spark.configure(
              idleOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
          == REVLibError.kOk) {
        return true;
      }
    }
    return false;
  }

  @Override
  public void setCoastOverride(boolean coast) {
    setCoastOverride(main, coast);
    for (SparkMax spark : followers) {
      setCoastOverride(spark, coast);
    }
  }

  private void setCoastOverride(SparkMax spark, boolean coast) {
    threadPoolExecutor.submit(
        () -> {
          if (coast) {
            IdleMode configured = spark.configAccessor.getIdleMode();
            if (configureIdleMode(spark, IdleMode.kCoast)) {
              configuredIdleModes.putIfAbsent(spark, configured);
            }
          } else if (configuredIdleModes.containsKey(spark)
              && configureIdleMode(spark, configuredIdleModes.get(spark))) {
            configuredIdleModes.remove(spark);
          }
        });
  }

  @Override
  public void setNeutralBrake(boolean wantsBrake) {
    var idleMode =
        wantsBrake
            ? com.revrobotics.spark.config.SparkBaseConfig.IdleMode.kBrake
            : com.revrobotics.spark.config.SparkBaseConfig.IdleMode.kCoast;
    config.idleMode(idleMode);
    setNeutralMode(main, idleMode);
    for (SparkMax spark : followers) {
      setNeutralMode(spark, idleMode);
    }
  }

  @Override
  public void useSoftLimits(boolean enable) {
    UnaryOperator<SparkMaxConfig> configChanger =
        (config) -> {
          config.softLimit.forwardSoftLimitEnabled(enable);
          config.softLimit.reverseSoftLimitEnabled(enable);
          return config;
        };

    changeMainConfig(configChanger);
  }

  @Override
  public void setSupplyCurrentLimit(Current perMotorLimit) {
    // SPARK MAX only has an output (stator) smart limit. Stator current is always >= supply
    // current, so limiting it also caps the battery draw.
    int amps = (int) Math.max(1, Math.round(perMotorLimit.in(Units.Amps)));
    config.smartCurrentLimit(amps);
    followerConfig.smartCurrentLimit(amps);

    // Only the limit is sent, without resetting or persisting, so PID and follow settings stay
    // and the flash isn't written every time the limit moves
    SparkMaxConfig limitOnly = new SparkMaxConfig();
    limitOnly.smartCurrentLimit(amps);
    main.configureAsync(
        limitOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    for (SparkMax spark : followers) {
      spark.configureAsync(
          limitOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
  }

  @Override
  public Gains getGains(int slot) {
    if (slotGains[slot] != null) {
      return slotGains[slot];
    }
    // Slot wasn't given in MotorIOSparkMaxConfig.gains, so read it from the motor.
    // Configs are applied on the executor thread, so wait for the queued ones or this reads old
    // gains
    try {
      threadPoolExecutor.submit(() -> {}).get();
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    } catch (java.util.concurrent.ExecutionException e) {
      // The empty task can't fail
    }
    ClosedLoopSlot clSlot = getClosedLoopSlot(slot);
    var closedLoop = main.configAccessor.closedLoop;
    return new Gains(
        closedLoop.getP(clSlot),
        closedLoop.getI(clSlot),
        closedLoop.getD(clSlot),
        closedLoop.feedForward.getkV(clSlot),
        closedLoop.feedForward.getkS(clSlot),
        closedLoop.feedForward.getkG(clSlot));
  }

  @Override
  public void setGains(int slot, Gains gains) {
    slotGains[slot] = gains;
    // Kept in the stored config too, so a later full configure doesn't undo the tuning
    applyGainsTo(config, slot, gains);

    // Only the gains are sent, without resetting or persisting, same as setSupplyCurrentLimit
    SparkMaxConfig gainsOnly = new SparkMaxConfig();
    applyGainsTo(gainsOnly, slot, gains);
    main.configureAsync(
        gainsOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /**
   * Writes gains into a config, always on the given slot (a slot-less kV(...) silently goes to slot
   * 0).
   */
  private static void applyGainsTo(SparkMaxConfig sparkConfig, int slot, Gains gains) {
    ClosedLoopSlot clSlot = getClosedLoopSlot(slot);
    sparkConfig
        .closedLoop
        .pid(gains.kP(), gains.kI(), gains.kD(), clSlot)
        .feedForward
        .kV(gains.kV(), clSlot)
        .kS(gains.kS(), clSlot)
        .kG(gains.kG(), clSlot);
  }

  @Override
  public SparkMaxConfig getMotorIOConfig() {
    return config;
  }

  @Override
  public void disabledPeriodic() {}

  public void setMainConfig(SparkMaxConfig configuration) {
    config = configuration;
    applyConfig(main, config);
  }

  public void changeMainConfig(UnaryOperator<SparkMaxConfig> configChanger) {
    setMainConfig(configChanger.apply(config));
  }

  public void setFollowerConfig(SparkMaxConfig configuration) {
    followerConfig = configuration;
    for (SparkMax spark : followers) {
      applyConfig(spark, followerConfig);
    }
  }

  public void changeFollowerConfig(UnaryOperator<SparkMaxConfig> configChanger) {
    setFollowerConfig(configChanger.apply(followerConfig));
  }

  /**
   * Creates a MotorIOSparkMax from a provided configuration.
   *
   * @param config Configuration to create MotorIOSparkMax from.
   */
  public MotorIOSparkMax(MotorIOSparkMaxConfig config) {
    super(config.unit, config.time, config.followerIDs.length);
    modeSetter = config.modeSetter;
    main = new SparkMax(config.mainID, MotorType.kBrushless);
    slotGains = config.gains.clone();
    for (int slot = 0; slot < slotGains.length; slot++) {
      if (slotGains[slot] != null) {
        applyGainsTo(config.mainConfig, slot, slotGains[slot]);
      }
    }
    setMainConfig(config.mainConfig);

    followers = new SparkMax[config.followerIDs.length];
    followerConfig = config.followerConfig;
    for (int i = 0; i < config.followerIDs.length; i++) {
      followers[i] = new SparkMax(config.followerIDs[i], MotorType.kBrushless);

      // Evaluates alignment rules: Opposed sets invert parameter to true, Aligned sets it to false
      boolean isInverted =
          (config.followerAlignment.length > i)
              && (config.followerAlignment[i] == MotorAlignmentValue.Opposed);

      // Configure the follower and its follow relationship together. Applying
      // followerConfig afterward would reset the follow relationship.
      SparkMaxConfig fConfig = new SparkMaxConfig();
      fConfig.apply(followerConfig);
      fConfig.follow(config.mainID, isInverted);
      followers[i].configure(
          fConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
    registerCanDevices(config.bus, config.mainID, config.followerIDs, null);
  }

  private static ClosedLoopSlot getClosedLoopSlot(int slot) {
    switch (slot) {
      case 0:
        return ClosedLoopSlot.kSlot0;
      case 1:
        return ClosedLoopSlot.kSlot1;
      case 2:
        return ClosedLoopSlot.kSlot2;
      case 3:
        return ClosedLoopSlot.kSlot3;
      default:
        throw new IllegalArgumentException("Invalid slot number: " + slot);
    }
  }

  /**
   * Configuration for a MotorIOSparkMax. Smart Motion control is on slot 0, velocity on slot 1, and
   * position PID on slot 2.
   */
  public static class MotorIOSparkMaxConfig {
    public AngleUnit unit = Units.Rotations;
    public TimeUnit time = Units.Seconds;
    public int mainID = -1;

    /** CAN bus of the main and followers, for the CAN health monitor. */
    public String bus = CanDeviceRegistry.RIO_BUS;

    public SparkMaxConfig mainConfig = new SparkMaxConfig();
    public int[] followerIDs = new int[0];
    public MotorAlignmentValue[] followerAlignment =
        new MotorAlignmentValue[0]; // Mapped replacement array
    public SparkMaxConfig followerConfig = new SparkMaxConfig();
    public ControlModeSetter modeSetter = new ControlModeSetter();
    // Gains per slot (index = slot number). Applied to mainConfig on the right slot and used as
    // the tuning start values. Leave a slot null to configure it in mainConfig instead
    public Gains[] gains = new Gains[4];
  }

  public static class ControlModeSetter {
    public void setVoltage(SparkMax spark, Voltage voltage) {
      spark.setVoltage(voltage.in(Units.Volts));
    }

    public void setDutyCycle(SparkMax spark, Dimensionless percent) {
      spark.set(percent.in(Units.Percent) / 100.0);
    }

    public void setSmartMotion(SparkMax spark, Angle mechanismPosition, int slot) {
      spark
          .getClosedLoopController()
          .setSetpoint(
              mechanismPosition.in(Units.Rotations),
              ControlType.kMAXMotionPositionControl,
              ClosedLoopSlot.kSlot0);
    }

    public void setVelocity(SparkMax spark, AngularVelocity mechanismVelocity, int slot) {
      spark
          .getClosedLoopController()
          .setSetpoint(
              mechanismVelocity.in(AngularVelocityUnit.combine(Rotation, Minute)),
              ControlType.kVelocity,
              getClosedLoopSlot(slot));
    }

    public void setMAXMotionVelocity(SparkMax spark, AngularVelocity mechanismVelocity, int slot) {
      spark
          .getClosedLoopController()
          .setSetpoint(
              mechanismVelocity.in(AngularVelocityUnit.combine(Rotation, Minute)),
              ControlType.kMAXMotionVelocityControl,
              getClosedLoopSlot(slot));
    }

    public void setPosition(SparkMax spark, Angle mechanismPosition, int slot) {
      spark
          .getClosedLoopController()
          .setSetpoint(
              mechanismPosition.in(Units.Rotations),
              ControlType.kPosition,
              getClosedLoopSlot(slot));
    }
  }

  @Override
  public boolean getConfigFailed() {
    return configFailed;
  }

  public SparkMax getMain() {
    return main;
  }
}
