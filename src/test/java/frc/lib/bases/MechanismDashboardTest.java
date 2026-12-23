package frc.lib.bases;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.lib.dashboard.CoastSwitch;
import frc.lib.io.MotorIO.Gains;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOSparkMax;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The coast and disable switches every mechanism has, on a SPARK that normally brakes. */
class MechanismDashboardTest {
  private static final double KP = 0.25;
  private static MotorSubsystem<SparkMaxConfig, MotorIOSparkMax> mechanism;
  private static SparkMax spark;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    var config = new MotorIOSparkMax.MotorIOSparkMaxConfig();
    config.mainID = 61;
    config.mainConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(25);
    config.gains[0] = new Gains(KP, 0.0, 0.0, 0.0, 0.0, 0.0);
    mechanism = new MotorSubsystem<>(new MotorIOSparkMax(config), "Test Mechanism");
    spark = mechanism.getIO().getMain();
  }

  @BeforeEach
  void startDisabled() throws InterruptedException {
    CoastSwitch.setNow(false);
    mechanism.dashboard.setDisabledNow(false);
    enableRobot(false);
    mechanism.periodic();
    waitFor(() -> idleMode() == IdleMode.kBrake);
  }

  @Test
  void coastingKeepsTheRestOfTheConfigAndGoesBackToBrake() throws InterruptedException {
    CoastSwitch.setNow(true);
    mechanism.periodic();
    waitFor(() -> idleMode() == IdleMode.kCoast);
    assertEquals(KP, spark.configAccessor.closedLoop.getP(), 1e-6);
    assertEquals(25, spark.configAccessor.getSmartCurrentLimit());

    CoastSwitch.setNow(false);
    mechanism.periodic();
    waitFor(() -> idleMode() == IdleMode.kBrake);
    assertEquals(KP, spark.configAccessor.closedLoop.getP(), 1e-6);
  }

  @Test
  void enablingTheRobotEndsCoasting() throws InterruptedException {
    CoastSwitch.setNow(true);
    mechanism.periodic();
    waitFor(() -> idleMode() == IdleMode.kCoast);

    enableRobot(true);
    assertFalse(CoastSwitch.isActive());
    mechanism.periodic();
    waitFor(() -> idleMode() == IdleMode.kBrake);
  }

  @Test
  void coastDoesNothingWhileEnabled() {
    enableRobot(true);
    CoastSwitch.setNow(true);
    assertFalse(CoastSwitch.isActive());
  }

  @Test
  void theDisableSwitchStopsTheMechanismUntilItIsTurnedOff() {
    mechanism.dashboard.setDisabledNow(true);
    mechanism.periodic();
    assertFalse(mechanism.getIO().getEnabled());
    // Commands still ask for movement, but nothing reaches the motor
    mechanism.applySetpoint(Setpoint.withVoltageSetpoint(Units.Volts.of(6.0)));
    assertFalse(mechanism.getIO().getEnabled());

    mechanism.dashboard.setDisabledNow(false);
    mechanism.periodic();
    assertTrue(mechanism.getIO().getEnabled());
  }

  private static IdleMode idleMode() {
    return spark.configAccessor.getIdleMode();
  }

  private static void enableRobot(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  /** The SPARK is configured on another thread. */
  private static void waitFor(BooleanSupplier condition) throws InterruptedException {
    for (int i = 0; i < 200 && !condition.getAsBoolean(); i++) {
      Thread.sleep(10);
    }
    assertTrue(condition.getAsBoolean());
  }
}
