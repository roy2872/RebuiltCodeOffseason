package frc.lib.bases;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.dashboard.CoastSwitch;
import frc.lib.dashboard.DashboardSwitch;
import frc.lib.dashboard.VisionDashboard;
import frc.lib.io.MotorIO;
import frc.lib.util.TunableNumber;
import java.util.Optional;

/**
 * What the dashboard shows and controls for one mechanism, under Mechanisms/&lt;name&gt;/. Every
 * {@link MotorSubsystem} has one. A disconnected motor's alert comes from the CAN health monitor.
 */
class MechanismDashboard {
  private static final TunableNumber hotCelsius = new TunableNumber("Mechanisms/HotCelsius", 70.0);
  // The hot warning clears this far below the limit, so it doesn't flicker
  private static final double HOT_HYSTERESIS_CELSIUS = 5.0;

  private final MotorIO<?> io;
  private final String name;
  private final String table;
  private final DashboardSwitch disableSwitch;
  private final CoastSwitch.Listener coast;
  private final Alert hotAlert;
  // One late CAN frame isn't a disconnected motor
  private final Debouncer connectedDebouncer = new Debouncer(0.5, DebounceType.kBoth);
  private boolean wasDisabled = false;
  private boolean hot = false;

  MechanismDashboard(MotorIO<?> io, String name) {
    this.io = io;
    this.name = name;
    table = "Mechanisms/" + name + "/";
    disableSwitch =
        new DashboardSwitch(table + "Disable", false, name + " is switched off on the dashboard");
    coast = new CoastSwitch.Listener(io::setCoastOverride);
    hotAlert = new Alert("", AlertType.kWarning);
    connectedDebouncer.calculate(true);
  }

  /**
   * @param atTarget whether the mechanism reached its setpoint, empty if it has no such thing
   */
  void periodic(Optional<Boolean> atTarget) {
    // Only on a change, so code that calls disable() or enable() itself still works
    boolean disabled = disableSwitch.get();
    if (disabled != wasDisabled) {
      wasDisabled = disabled;
      if (disabled) {
        io.disable();
      } else {
        io.enable();
      }
    }
    coast.periodic();

    double celsius = io.getHottestCelsius();
    hot = celsius >= hotCelsius.getAsDouble() - (hot ? HOT_HYSTERESIS_CELSIUS : 0.0);
    hotAlert.setText(String.format("%s is hot: %.0f C", name, celsius));
    hotAlert.set(hot);

    SmartDashboard.putBoolean(
        table + "Connected", connectedDebouncer.calculate(io.allMotorsConnected()));
    SmartDashboard.putString(table + "Temperature", VisionDashboard.formatCelsius(celsius));
    atTarget.ifPresent(value -> SmartDashboard.putBoolean(table + "At Target", value));
  }

  /** Same as the dashboard switch, applied right away (for tests). */
  void setDisabledNow(boolean value) {
    disableSwitch.setNow(value);
  }
}
