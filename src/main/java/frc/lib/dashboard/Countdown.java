package frc.lib.dashboard;

/** Helpers for a time left until something happens in the match. Infinite means it won't. */
public final class Countdown {
  private Countdown() {}

  /** The time as "12.3", or "--" when it is infinite. */
  public static String format(double secondsLeft) {
    return Double.isInfinite(secondsLeft) ? "--" : String.format("%.1f", secondsLeft);
  }

  /**
   * True for one pulse shortly before the end, such as for a controller rumble.
   *
   * @param leadSeconds how long before the end the pulse starts
   * @param pulseSeconds how long it lasts
   */
  public static boolean isPulse(double secondsLeft, double leadSeconds, double pulseSeconds) {
    return secondsLeft <= leadSeconds && secondsLeft > leadSeconds - pulseSeconds;
  }
}
