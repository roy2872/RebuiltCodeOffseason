package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import frc.lib.dashboard.DashboardSwitch;
import frc.robot.subsystems.vision.VisionConstants;

/**
 * Every driver/operator override as a dashboard switch, under /SmartDashboard/Overrides/. Any
 * switch that changes match behavior warns while it is on.
 */
public final class DashboardOverrides {
  /** Score even while our hub is inactive (skips the hub-shift feed lockout). */
  public static final DashboardSwitch HUB_ALWAYS_ACTIVE =
      override("Hub Always Active", false, true);

  /** Odometry only. Vision is still read and logged but not fused into the pose estimate. */
  public static final DashboardSwitch DISABLE_VISION = override("Disable Vision", false, true);

  /** The cameras reset the robot's angle by themselves when they are sure it is wrong. */
  public static final DashboardSwitch AUTO_HEADING_RESET =
      override(
          "Auto Heading Reset",
          VisionConstants.HeadingReset.AUTOMATIC_ON_ROBOT || !RobotBase.isReal(),
          false);

  /** Vision is unreliable: hub shots use the fixed close-shot preset instead of the table. */
  public static final DashboardSwitch VISION_FALLBACK_PRESETS =
      override("Vision Fallback Presets", false, true);

  /** Hub shots use a fixed flywheel speed trimmed by FlywheelBias instead of the shooting table. */
  public static final DashboardSwitch MANUAL_SHOOTING = override("Manual Shooting", true, false);

  /** The shoot button ferries instead of scoring in the hub. */
  public static final DashboardSwitch FORCE_FERRY = override("Force Ferry Mode", false, true);

  /** Driver translation is robot relative instead of field relative. */
  public static final DashboardSwitch ROBOT_RELATIVE =
      override("Robot Relative Drive", false, true);

  /**
   * Shooting does not turn the robot toward the target; the driver aims and feeding doesn't wait on
   * heading.
   */
  public static final DashboardSwitch DISABLE_SHOOT_AUTO_ALIGN =
      override("Disable Shoot Auto Align", false, true);

  // One-shot buttons: they turn themselves back off once their command starts
  public static final DashboardSwitch INTAKE_FORCE_HOME =
      override("Intake Force Home", false, false);
  public static final DashboardSwitch HOOD_FORCE_HOME = override("Hood Force Home", false, false);

  /** Sets the robot's angle from the cameras now, if they see at least two close tags. */
  public static final DashboardSwitch RESET_HEADING_FROM_VISION =
      override("Reset Heading From Vision", false, false);

  /** Runs the pit self test (robot must be enabled; Test mode runs it on its own). */
  public static final DashboardSwitch RUN_SELF_TEST = override("Run Self Test", false, false);

  private DashboardOverrides() {}

  /**
   * @param warnWhenOn for switches that change match behavior
   */
  private static DashboardSwitch override(String name, boolean defaultValue, boolean warnWhenOn) {
    return new DashboardSwitch(
        "Overrides/" + name, defaultValue, warnWhenOn ? "Override active: " + name : null);
  }
}
