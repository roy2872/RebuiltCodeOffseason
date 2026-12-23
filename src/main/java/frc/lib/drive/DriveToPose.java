package frc.lib.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Drives to a pose and stops there accurately: a pathfinder for the long distance, then profiled
 * PID straight to the target ({@link PoseAligner}) for the last bit. The idea is from team 254's
 * PathfindingAutoAlignCommand and team 6328's DriveToPose.
 *
 * <p>It switches at the switch distance, or a little earlier (at most 1 m) if the robot is too fast
 * to brake in that distance. Starting inside the switch distance skips the pathfinder. The last bit
 * is a straight line that doesn't avoid obstacles, so keep the switch distance short.
 *
 * <p>It ends when the robot is within tolerance and nearly stopped. It gives up if the last bit
 * takes too long (something is in the way), so an auto carries on; {@link #endReason()} tells
 * which.
 */
public class DriveToPose extends Command {
  /** If the path ends early: farther than this, plan again instead of driving blind. */
  private static final double MAX_STRAIGHT_METERS = 1.0;

  private static final int MAX_REPLANS = 2;

  /**
   * What the command needs from a drivetrain.
   *
   * @param subsystem the drive, as the command's requirement
   * @param pose the robot's estimated field pose
   * @param fieldSpeeds the robot's measured field-relative speeds
   * @param runRobotSpeeds drives at robot-relative speeds
   * @param pathfind makes a command that drives to a pose around obstacles. When interrupted it
   *     must leave the robot moving
   */
  public record Hooks(
      Subsystem subsystem,
      Supplier<Pose2d> pose,
      Supplier<ChassisSpeeds> fieldSpeeds,
      Consumer<ChassisSpeeds> runRobotSpeeds,
      Function<Pose2d, Command> pathfind,
      double periodSeconds) {}

  public enum Phase {
    IDLE,
    PATHFINDING,
    FINAL_APPROACH
  }

  public enum EndReason {
    NONE,
    ON_TARGET,
    /** The last bit took too long. */
    TIMED_OUT,
    /** The path kept ending far from the target. */
    NO_PATH,
    INTERRUPTED
  }

  private final Pose2d target;
  private final Hooks hooks;
  private final Supplier<DriveToPoseConfig> configSupplier;
  private final Timer approachTimer = new Timer();

  private DriveToPoseConfig config;
  private double approachSecondsAllowed;
  private Phase phase = Phase.IDLE;
  private EndReason endReason = EndReason.NONE;
  private Command path;
  private int replans;
  private PoseAligner aligner;

  /**
   * @param target field pose for the current alliance (already flipped)
   * @param config read each time the command starts
   */
  public DriveToPose(Pose2d target, Hooks hooks, Supplier<DriveToPoseConfig> config) {
    this.target = target;
    this.hooks = hooks;
    this.configSupplier = config;
    addRequirements(hooks.subsystem());
    setName("Drive To Pose");
  }

  @Override
  public void initialize() {
    config = configSupplier.get();
    endReason = EndReason.NONE;
    aligner = null;
    path = null;
    replans = 0;
    if (closeEnoughToSwitch()) {
      startFinalApproach();
    } else {
      startPath();
    }
    Logger.recordOutput("DriveToPose/Target", target);
    Logger.recordOutput("DriveToPose/EndReason", endReason);
  }

  @Override
  public void execute() {
    if (phase == Phase.PATHFINDING) {
      // Decided before driving, so only one of the two sends speeds in a loop
      if (closeEnoughToSwitch()) {
        startFinalApproach();
      } else if (path.isFinished()) {
        pathEndedEarly();
      }
    }
    if (phase == Phase.PATHFINDING) {
      path.execute();
    } else if (phase == Phase.FINAL_APPROACH) {
      Pose2d pose = hooks.pose().get();
      ChassisSpeeds speeds = aligner.calculate(pose);
      hooks
          .runRobotSpeeds()
          .accept(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, pose.getRotation()));
      Logger.recordOutput("DriveToPose/Setpoint", aligner.setpoint());
    }
    log();
  }

  @Override
  public boolean isFinished() {
    if (phase == Phase.FINAL_APPROACH) {
      if (aligner.isAtTarget(hooks.pose().get(), hooks.fieldSpeeds().get())) {
        endReason = EndReason.ON_TARGET;
      } else if (approachTimer.hasElapsed(approachSecondsAllowed)) {
        endReason = EndReason.TIMED_OUT;
      }
    }
    return endReason != EndReason.NONE;
  }

  @Override
  public void end(boolean interrupted) {
    stopPath();
    hooks.runRobotSpeeds().accept(new ChassisSpeeds());
    phase = Phase.IDLE;
    if (interrupted) {
      endReason = EndReason.INTERRUPTED;
    }
    log();
    Logger.recordOutput("DriveToPose/EndReason", endReason);
  }

  /** What it is doing now. */
  public Phase phase() {
    return phase;
  }

  /** Why the last run ended. */
  public EndReason endReason() {
    return endReason;
  }

  private void startPath() {
    phase = Phase.PATHFINDING;
    path = hooks.pathfind().apply(target);
    path.initialize();
  }

  private void pathEndedEarly() {
    if (distance() <= MAX_STRAIGHT_METERS) {
      startFinalApproach();
    } else if (replans < MAX_REPLANS) {
      replans++;
      stopPath();
      startPath();
    } else {
      stopPath();
      phase = Phase.IDLE;
      endReason = EndReason.NO_PATH;
    }
  }

  private void startFinalApproach() {
    stopPath();
    phase = Phase.FINAL_APPROACH;
    aligner =
        new PoseAligner(
            config, target, hooks.pose().get(), hooks.fieldSpeeds().get(), hooks.periodSeconds());
    approachSecondsAllowed = aligner.plannedSeconds() + config.settleSeconds();
    approachTimer.restart();
  }

  private void stopPath() {
    if (path != null) {
      // Always as interrupted: PathPlanner stops the robot when a path ends normally
      path.end(true);
      path = null;
    }
  }

  /** Within the switch distance, or farther out if the robot needs more room to brake. */
  private boolean closeEnoughToSwitch() {
    ChassisSpeeds speeds = hooks.fieldSpeeds().get();
    double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double stoppingDistance = speed * speed / (2.0 * config.maxAccel());
    return distance()
        <= Math.max(config.switchDistance(), Math.min(stoppingDistance, MAX_STRAIGHT_METERS));
  }

  private double distance() {
    return PoseAligner.distance(hooks.pose().get(), target);
  }

  private void log() {
    Logger.recordOutput("DriveToPose/Phase", phase);
    Logger.recordOutput("DriveToPose/DistanceLeft", distance());
    Logger.recordOutput(
        "DriveToPose/HeadingErrorDegrees",
        PoseAligner.headingErrorDegrees(hooks.pose().get(), target));
  }
}
