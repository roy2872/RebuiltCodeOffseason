package frc.lib.drive;

import frc.lib.util.TunableNumber;
import java.util.function.Supplier;

/**
 * The numbers {@link DriveToPose} uses. Meters, seconds and degrees.
 *
 * @param switchDistance stop pathfinding and drive straight at the target when this close
 * @param translationKp speed added per meter the robot is off its planned position
 * @param headingKp turning speed added per unit of heading error, in 1/s
 * @param maxSpeed final approach speed limit, m/s
 * @param maxAccel final approach acceleration, m/s^2. Keep it above the pathfinder's, so the robot
 *     can always stop in time after the handover
 * @param maxTurnDegreesPerSec final approach turning limit
 * @param maxTurnAccelDegreesPerSecSq final approach turning acceleration
 * @param toleranceMeters how close counts as there
 * @param toleranceDegrees how close in heading counts as there
 * @param endSpeed the robot must also be slower than this, so it doesn't end by driving past
 * @param endTurnDegreesPerSec the same for turning
 * @param lagSeconds how long after a command the wheels reach the commanded speed. Speeds are sent
 *     this much ahead of time, so the robot doesn't brake late and drive past the target
 * @param settleSeconds how long past the planned arrival to keep trying before giving up
 */
public record DriveToPoseConfig(
    double switchDistance,
    double translationKp,
    double headingKp,
    double maxSpeed,
    double maxAccel,
    double maxTurnDegreesPerSec,
    double maxTurnAccelDegreesPerSecSq,
    double toleranceMeters,
    double toleranceDegrees,
    double endSpeed,
    double endTurnDegreesPerSec,
    double lagSeconds,
    double settleSeconds) {

  /**
   * Puts every number on the dashboard under {@code TunableNumbers/<name>/}. The supplier returns
   * the current values; a change is used from the next time the command starts. Call it once per
   * robot, not once per command.
   */
  public static Supplier<DriveToPoseConfig> tunable(String name, DriveToPoseConfig defaults) {
    var switchDistance = new TunableNumber(name + "/SwitchDistance", defaults.switchDistance);
    var translationKp = new TunableNumber(name + "/TranslationKp", defaults.translationKp);
    var headingKp = new TunableNumber(name + "/HeadingKp", defaults.headingKp);
    var maxSpeed = new TunableNumber(name + "/MaxSpeed", defaults.maxSpeed);
    var maxAccel = new TunableNumber(name + "/MaxAccel", defaults.maxAccel);
    var maxTurn = new TunableNumber(name + "/MaxTurnDegPerSec", defaults.maxTurnDegreesPerSec);
    var maxTurnAccel =
        new TunableNumber(name + "/MaxTurnAccelDegPerSecSq", defaults.maxTurnAccelDegreesPerSecSq);
    var toleranceMeters = new TunableNumber(name + "/ToleranceMeters", defaults.toleranceMeters);
    var toleranceDegrees = new TunableNumber(name + "/ToleranceDegrees", defaults.toleranceDegrees);
    var endSpeed = new TunableNumber(name + "/EndSpeed", defaults.endSpeed);
    var endTurn = new TunableNumber(name + "/EndTurnDegPerSec", defaults.endTurnDegreesPerSec);
    var lagSeconds = new TunableNumber(name + "/LagSeconds", defaults.lagSeconds);
    var settleSeconds = new TunableNumber(name + "/SettleSeconds", defaults.settleSeconds);
    return () ->
        new DriveToPoseConfig(
            switchDistance.getAsDouble(),
            translationKp.getAsDouble(),
            headingKp.getAsDouble(),
            maxSpeed.getAsDouble(),
            maxAccel.getAsDouble(),
            maxTurn.getAsDouble(),
            maxTurnAccel.getAsDouble(),
            toleranceMeters.getAsDouble(),
            toleranceDegrees.getAsDouble(),
            endSpeed.getAsDouble(),
            endTurn.getAsDouble(),
            lagSeconds.getAsDouble(),
            settleSeconds.getAsDouble());
  }
}
