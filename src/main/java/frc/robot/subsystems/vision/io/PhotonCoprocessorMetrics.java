package frc.robot.subsystems.vision.io;

import edu.wpi.first.networktables.MultiSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.ProtobufSubscriber;
import edu.wpi.first.util.protobuf.Protobuf;
import java.util.Arrays;
import java.util.Optional;
import org.photonvision.proto.Photon.ProtobufDeviceMetrics;
import us.hebi.quickbuf.Descriptors.Descriptor;

/**
 * Reads the CPU use of the coprocessor a PhotonVision camera is plugged into. PhotonVision reports
 * it per coprocessor, so cameras that share one report the same numbers.
 */
final class PhotonCoprocessorMetrics {
  private static final double SEARCH_PERIOD_SEC = 1.0;

  private final String cameraName;
  // The same calls PhotonVision publishes with, slash included, so the topic paths match
  private final NetworkTable root = NetworkTableInstance.getDefault().getTable("/photonvision");
  private final NetworkTable coprocessors = root.getSubTable("coprocessors");
  private final NetworkTable metrics = root.getSubTable("/metrics");

  // Topics can only be listed while something is subscribed to them
  @SuppressWarnings("unused")
  private final MultiSubscriber discovery =
      new MultiSubscriber(
          NetworkTableInstance.getDefault(),
          new String[] {coprocessors.getPath() + "/", metrics.getPath() + "/"});

  private ProtobufSubscriber<ProtobufDeviceMetrics> subscriber = null;
  private double lastSearchTime = Double.NEGATIVE_INFINITY;

  PhotonCoprocessorMetrics(String cameraName) {
    this.cameraName = cameraName;
  }

  /** The latest metrics, or empty while the camera's coprocessor hasn't reported any. */
  Optional<ProtobufDeviceMetrics> get(double now) {
    if (subscriber == null && now - lastSearchTime >= SEARCH_PERIOD_SEC) {
      lastSearchTime = now;
      findHostname()
          .ifPresent(
              hostname ->
                  subscriber =
                      metrics.getProtobufTopic(hostname, new MetricsProto()).subscribe(null));
    }
    return subscriber == null ? Optional.empty() : Optional.ofNullable(subscriber.get());
  }

  /** Every coprocessor lists its hostname and cameras in a table named after its MAC address. */
  private Optional<String> findHostname() {
    for (String mac : coprocessors.getSubTables()) {
      NetworkTable coprocessor = coprocessors.getSubTable(mac);
      String[] cameras = coprocessor.getEntry("cameraNames").getStringArray(new String[0]);
      String hostname = coprocessor.getEntry("hostname").getString("");
      if (!hostname.isEmpty() && Arrays.asList(cameras).contains(cameraName)) {
        return Optional.of(hostname);
      }
    }
    return Optional.empty();
  }

  /** PhotonLib has the message but no converter for it, so this hands over the message itself. */
  static final class MetricsProto
      implements Protobuf<ProtobufDeviceMetrics, ProtobufDeviceMetrics> {
    @Override
    public Class<ProtobufDeviceMetrics> getTypeClass() {
      return ProtobufDeviceMetrics.class;
    }

    @Override
    public Descriptor getDescriptor() {
      return ProtobufDeviceMetrics.getDescriptor();
    }

    @Override
    public ProtobufDeviceMetrics createMessage() {
      return ProtobufDeviceMetrics.newInstance();
    }

    @Override
    public ProtobufDeviceMetrics unpack(ProtobufDeviceMetrics message) {
      return message.clone();
    }

    @Override
    public void pack(ProtobufDeviceMetrics message, ProtobufDeviceMetrics value) {
      message.copyFrom(value);
    }
  }
}
