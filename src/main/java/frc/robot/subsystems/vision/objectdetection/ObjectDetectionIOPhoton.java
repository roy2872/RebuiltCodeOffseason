package frc.robot.subsystems.vision.objectdetection;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayDeque;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * PhotonVision camera running an object detection pipeline. A colored shape pipeline works too: it
 * reports no class or confidence, so those checks are skipped.
 */
public class ObjectDetectionIOPhoton implements ObjectDetectionIO {
  protected final PhotonCamera camera;
  // When each frame of the last second arrived
  private final ArrayDeque<Double> frameTimes = new ArrayDeque<>();

  public ObjectDetectionIOPhoton(ObjectDetectionConfig config) {
    camera = new PhotonCamera(config.name());
    camera.setPipelineIndex(config.pipelineIndex());
  }

  /** Angle above the image center. PhotonVision measures it after turning by the target's yaw. */
  protected Rotation2d pitchOf(PhotonTrackedTarget target) {
    return Rotation2d.fromDegrees(target.getPitch());
  }

  @Override
  public void updateInputs(ObjectDetectionIOInputs inputs) {
    inputs.connected = camera.isConnected();

    double now = Timer.getFPGATimestamp();
    PhotonPipelineResult latest = null;
    for (var result : camera.getAllUnreadResults()) {
      latest = result;
      frameTimes.add(now);
    }
    while (!frameTimes.isEmpty() && now - frameTimes.peek() >= 1.0) {
      frameTimes.remove();
    }
    inputs.fps = frameTimes.size();

    if (latest != null) {
      inputs.frameTimestamp = latest.getTimestampSeconds();
      inputs.latencyMs = latest.metadata.getLatencyMillis();
      inputs.detections =
          latest.getTargets().stream()
              // Tags, if someone left the camera on an AprilTag pipeline
              .filter(target -> target.getFiducialId() < 0)
              .map(
                  target ->
                      new Detection(
                          Rotation2d.fromDegrees(target.getYaw()),
                          pitchOf(target),
                          target.getArea(),
                          target.getDetectedObjectClassID(),
                          target.getDetectedObjectConfidence()))
              .toArray(Detection[]::new);
    }
    if (!inputs.connected) {
      inputs.latencyMs = Double.NaN;
      inputs.detections = new Detection[0];
    }
  }
}
