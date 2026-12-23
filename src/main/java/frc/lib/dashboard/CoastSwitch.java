package frc.lib.dashboard;

import edu.wpi.first.wpilibj.DriverStation;
import java.util.function.Consumer;

/**
 * The dashboard switch that lets people move the disabled robot by hand: every motor coasts instead
 * of braking. It only works while disabled, and turns itself off when the robot is enabled.
 *
 * <p>Every MotorSubsystem follows it. Anything else with motors, such as a swerve drive, follows it
 * with a {@link Listener}.
 *
 * <p>Anything that was only held up by its motor's brake can fall when this is switched on.
 */
public final class CoastSwitch {
  private static final DashboardSwitch button =
      new DashboardSwitch("Coast", false, "Coast is on: wheels and mechanisms move freely");

  private CoastSwitch() {}

  /** Whether motors should coast right now. */
  public static boolean isActive() {
    if (button.get() && DriverStation.isEnabled()) {
      button.set(false);
    }
    return button.get() && DriverStation.isDisabled();
  }

  /** Same as the dashboard switch, applied right away (for tests). */
  public static void setNow(boolean value) {
    button.setNow(value);
  }

  /** Tells one subsystem when to start and stop coasting. */
  public static class Listener {
    private final Consumer<Boolean> setCoast;
    private boolean coasting = false;

    /**
     * @param setCoast called with true to coast and false to go back to normal, only on a change
     */
    public Listener(Consumer<Boolean> setCoast) {
      this.setCoast = setCoast;
    }

    /** Call every loop. */
    public void periodic() {
      boolean active = isActive();
      if (active != coasting) {
        coasting = active;
        setCoast.accept(active);
      }
    }
  }
}
