package frc.lib.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * The math of a final approach: from wherever the robot is, straight to a target pose. It only
 * turns poses into speeds, so it can be tested without a robot.
 *
 * <p>There are three motion profiles: towards the target, sideways to that line, and heading. Each
 * starts at the robot's current speed, so taking over from a moving robot is smooth. Sideways speed
 * is braked to zero and the robot is brought back onto the line.
 */
public final class PoseAligner {
  private final DriveToPoseConfig config;
  private final Pose2d target;
  private final Rotation2d lineAngle; // from the target to where the approach started
  private final MovingStartProfile along;
  private final MovingStartProfile sideways;
  private final MovingStartProfile heading;

  /**
   * @param fieldSpeeds the robot's current field-relative speeds
   * @param periodSeconds how often {@link #calculate} will be called
   */
  public PoseAligner(
      DriveToPoseConfig config,
      Pose2d target,
      Pose2d pose,
      ChassisSpeeds fieldSpeeds,
      double periodSeconds) {
    this.config = config;
    this.target = target;
    Translation2d fromTarget = pose.getTranslation().minus(target.getTranslation());
    double distance = fromTarget.getNorm();
    lineAngle = distance > 1e-6 ? fromTarget.getAngle() : Rotation2d.kZero;
    Translation2d velocity =
        new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond)
            .rotateBy(lineAngle.unaryMinus());

    along =
        new MovingStartProfile(
            config.maxSpeed(), config.maxAccel(), periodSeconds, distance, velocity.getX());
    sideways =
        new MovingStartProfile(
            config.maxSpeed(), config.maxAccel(), periodSeconds, 0.0, velocity.getY());
    heading = // the heading error, so the target is at zero
        new MovingStartProfile(
            Math.toRadians(config.maxTurnDegreesPerSec()),
            Math.toRadians(config.maxTurnAccelDegreesPerSecSq()),
            periodSeconds,
            pose.getRotation().minus(target.getRotation()).getRadians(),
            fieldSpeeds.omegaRadiansPerSecond);
  }

  /** The field-relative speeds for this loop. Call once per loop: it moves the profiles along. */
  public ChassisSpeeds calculate(Pose2d pose) {
    Translation2d position =
        pose.getTranslation().minus(target.getTranslation()).rotateBy(lineAngle.unaryMinus());
    double headingError = pose.getRotation().minus(target.getRotation()).getRadians();
    double alongSpeed = speed(along, config.translationKp(), position.getX());
    double sidewaysSpeed = speed(sideways, config.translationKp(), position.getY());
    double omega =
        speed(
            heading,
            config.headingKp(),
            // The same angle as headingError, on the profile's side of the +-180 degree wrap
            heading.state().position
                + MathUtil.angleModulus(headingError - heading.state().position));
    Translation2d velocity = new Translation2d(alongSpeed, sidewaysSpeed).rotateBy(lineAngle);
    return new ChassisSpeeds(velocity.getX(), velocity.getY(), omega);
  }

  /**
   * The planned speed for when the wheels get there, plus a correction for how far off the plan the
   * robot is now.
   */
  private double speed(MovingStartProfile profile, double kp, double position) {
    double correction = kp * (profile.state().position - position);
    profile.step();
    return profile.speedAfter(config.lagSeconds()) + correction;
  }

  /** Whether the robot is within tolerance of the target and has nearly stopped. */
  public boolean isAtTarget(Pose2d pose, ChassisSpeeds fieldSpeeds) {
    return distance(pose, target) <= config.toleranceMeters()
        && headingErrorDegrees(pose, target) <= config.toleranceDegrees()
        && Math.hypot(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond)
            <= config.endSpeed()
        && Math.abs(Math.toDegrees(fieldSpeeds.omegaRadiansPerSecond))
            <= config.endTurnDegreesPerSec();
  }

  /** How long the rest of the approach should take, if the robot keeps up with the profiles. */
  public double plannedSeconds() {
    return Math.max(along.seconds(), Math.max(sideways.seconds(), heading.seconds()));
  }

  /** Where the profiles want the robot now, for logging. */
  public Pose2d setpoint() {
    Translation2d offset =
        new Translation2d(along.state().position, sideways.state().position).rotateBy(lineAngle);
    return new Pose2d(
        target.getTranslation().plus(offset),
        target.getRotation().plus(new Rotation2d(heading.state().position)));
  }

  static double distance(Pose2d pose, Pose2d target) {
    return pose.getTranslation().getDistance(target.getTranslation());
  }

  static double headingErrorDegrees(Pose2d pose, Pose2d target) {
    return Math.abs(pose.getRotation().minus(target.getRotation()).getDegrees());
  }
}
