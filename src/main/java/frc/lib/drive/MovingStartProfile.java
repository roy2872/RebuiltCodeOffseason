package frc.lib.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;

/**
 * A motion profile to zero that never jumps in speed, whatever the starting motion.
 *
 * <p>WPILib's {@link TrapezoidProfile} assumes the robot can still stop before the goal, and that
 * it starts below the speed limit. Otherwise its first step is a sudden change of speed. Here the
 * profile brakes first in that case, drives past the goal if it must, and comes back.
 */
final class MovingStartProfile {
  private static final double MAX_SECONDS = 20.0;

  private final double maxAccel;
  private final double periodSeconds;
  private final TrapezoidProfile profile;
  private State state;

  MovingStartProfile(
      double maxSpeed, double maxAccel, double periodSeconds, double position, double speed) {
    this.maxAccel = maxAccel;
    this.periodSeconds = periodSeconds;
    this.state = new State(position, speed);
    profile =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(Math.max(maxSpeed, Math.abs(speed)), maxAccel));
  }

  /** Where the robot should be now. */
  State state() {
    return state;
  }

  /** Moves on by one loop. */
  void step() {
    state = next(state);
  }

  /** The planned speed this long from now. */
  double speedAfter(double seconds) {
    State ahead = state;
    for (int i = 0; i < Math.round(seconds / periodSeconds); i++) {
      ahead = next(ahead);
    }
    return ahead.velocity;
  }

  /** How long it takes from here, at most 20 s. */
  double seconds() {
    State ahead = state;
    double seconds = 0.0;
    while (seconds < MAX_SECONDS
        && (Math.abs(ahead.position) > 1e-3 || Math.abs(ahead.velocity) > 1e-3)) {
      ahead = next(ahead);
      seconds += periodSeconds;
    }
    return seconds;
  }

  private State next(State from) {
    boolean movingAway = from.position * from.velocity > 0.0;
    double stoppingDistance = from.velocity * from.velocity / (2.0 * maxAccel);
    if (!movingAway && stoppingDistance > Math.abs(from.position)) {
      double change =
          MathUtil.clamp(-from.velocity, -maxAccel * periodSeconds, maxAccel * periodSeconds);
      double velocity = from.velocity + change;
      return new State(from.position + (from.velocity + velocity) / 2.0 * periodSeconds, velocity);
    }
    return profile.calculate(periodSeconds, from, new State());
  }
}
