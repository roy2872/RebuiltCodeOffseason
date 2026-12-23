package frc.lib.dashboard;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * An on/off switch on the dashboard, under /SmartDashboard/. Its value is logged, so replay sees
 * the same values the robot used. It can raise a warning while it is on, so nobody plays a match
 * with it left on by accident.
 */
public class DashboardSwitch {
  private static final List<DashboardSwitch> ALL = new ArrayList<>();

  private final LoggedNetworkBoolean entry;
  private final Alert alert; // null when this switch doesn't warn

  /** A switch that is off by default and never warns. */
  public DashboardSwitch(String key) {
    this(key, false, null);
  }

  /**
   * @param key name under /SmartDashboard/, such as "Overrides/Disable Vision"
   * @param warning shown while the switch is on, or null for none
   */
  public DashboardSwitch(String key, boolean defaultValue, String warning) {
    entry = new LoggedNetworkBoolean("/SmartDashboard/" + key, defaultValue);
    alert = warning == null ? null : new Alert(warning, AlertType.kWarning);
    ALL.add(this);
  }

  /** Updates every switch's warning. Call once per loop. */
  public static void updateAlerts() {
    for (DashboardSwitch dashboardSwitch : ALL) {
      if (dashboardSwitch.alert != null) {
        dashboardSwitch.alert.set(dashboardSwitch.get());
      }
    }
  }

  /** The value as of the start of this loop. */
  public boolean get() {
    return entry.get();
  }

  /** Sets the value. Like a dashboard edit, {@link #get()} sees it starting next loop. */
  public void set(boolean value) {
    entry.set(value);
  }

  /** Sets the value and makes {@link #get()} see it right away (for tests and one-off setup). */
  public void setNow(boolean value) {
    entry.set(value);
    entry.periodic();
  }

  /**
   * Makes this a button: runs {@code command} each time it is switched on, then switches it back
   * off. Unlike a command put on the dashboard, replay sees it pressed.
   */
  public void bindOneShot(Command command) {
    new Trigger(this::get)
        .onTrue(Commands.runOnce(() -> set(false)).ignoringDisable(true).andThen(command));
  }
}
