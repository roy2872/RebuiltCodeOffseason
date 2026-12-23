package frc.lib.dashboard;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashMap;
import java.util.Map;

/** Shows how the cameras are doing, and how fresh the position they give is, under Cameras/. */
public class VisionDashboard {
  private static final String TABLE = "Cameras/";
  // Cameras are slower than the loop, so a tag counts as seen for a moment after
  private static final double TAG_SEEN_SECONDS = 0.25;

  private record TagSighting(double time, int count) {}

  private final Map<String, TagSighting> lastSightings = new HashMap<>();
  private double lastAcceptedTime = Double.NaN;
  private String lastRejectReason = "None";

  /**
   * Shows one camera. Call every loop.
   *
   * @param tagCount tags in the frames that arrived this loop
   * @param celsius the camera's temperature, NaN if it doesn't report one
   */
  public void updateCamera(
      String name, boolean connected, int tagCount, double fps, double celsius) {
    double now = Timer.getFPGATimestamp();
    if (tagCount > 0) {
      lastSightings.put(name, new TagSighting(now, tagCount));
    }
    TagSighting last = lastSightings.get(name);
    boolean seesTag = connected && last != null && now - last.time() <= TAG_SEEN_SECONDS;

    String table = TABLE + name + "/";
    SmartDashboard.putBoolean(table + "Connected", connected);
    SmartDashboard.putBoolean(table + "Sees Tag", seesTag);
    SmartDashboard.putNumber(table + "Tag Count", seesTag ? last.count() : 0);
    SmartDashboard.putNumber(table + "FPS", Math.round(fps));
    SmartDashboard.putString(table + "Temperature", formatCelsius(celsius));
  }

  /** Call when a camera's position was used. */
  public void positionAccepted() {
    lastAcceptedTime = Timer.getFPGATimestamp();
  }

  /** Call when a camera's position was ignored. */
  public void positionRejected(String reason) {
    lastRejectReason = reason;
  }

  /** Shows how fresh the position is. Call every loop. */
  public void updatePosition() {
    // "--" until the first accepted position
    SmartDashboard.putString(
        TABLE + "Seconds Since Update",
        Double.isNaN(lastAcceptedTime)
            ? "--"
            : String.format("%.1f", Timer.getFPGATimestamp() - lastAcceptedTime));
    SmartDashboard.putString(TABLE + "Last Reject Reason", lastRejectReason);
  }

  /** "45 C", or "--" when there is no temperature (NaN). */
  public static String formatCelsius(double celsius) {
    return Double.isNaN(celsius) ? "--" : String.format("%.0f C", celsius);
  }
}
