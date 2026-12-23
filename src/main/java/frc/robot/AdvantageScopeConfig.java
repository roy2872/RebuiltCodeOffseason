package frc.robot;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.camera.RobotCamera;
import java.io.IOException;
import java.lang.reflect.Modifier;
import java.math.BigDecimal;
import java.math.RoundingMode;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Copies every camera in {@link VisionConstants.Cameras} to the "cameras" of AdvantageScope's
 * config.json, so its 3D view can look through them. Runs on the computer after each compile (see
 * updateAdvantageScope in build.gradle), never on the robot.
 */
public final class AdvantageScopeConfig {
  private static final String CAMERAS_KEY = "\"cameras\":";

  private AdvantageScopeConfig() {}

  /**
   * @param args path of config.json
   */
  public static void main(String[] args) throws IOException {
    Path file = Path.of(args[0]);
    String config = Files.readString(file);
    String updated = withCameras(config, cameras());
    if (!updated.equals(config)) {
      Files.writeString(file, updated);
      System.out.println("Updated the cameras in " + file + ". Restart AdvantageScope to see them");
    }
  }

  /** Every camera in {@link VisionConstants.Cameras}, so a new one can't be forgotten here. */
  static List<RobotCamera> cameras() {
    List<RobotCamera> cameras = new ArrayList<>();
    for (var field : VisionConstants.Cameras.class.getFields()) {
      if (!Modifier.isStatic(field.getModifiers())) continue;
      try {
        if (field.get(null) instanceof RobotCamera camera) {
          cameras.add(camera);
        }
      } catch (IllegalAccessException e) {
        throw new IllegalStateException(e); // getFields only gives public ones
      }
    }
    return cameras;
  }

  /** Replaces the "cameras" list and leaves the rest of the file as it is. */
  static String withCameras(String config, List<RobotCamera> cameras) {
    int key = config.indexOf(CAMERAS_KEY);
    int start = key < 0 ? -1 : config.indexOf('[', key);
    if (start < 0) {
      throw new IllegalArgumentException("config.json has no \"cameras\" list");
    }
    // The matching bracket. Camera names don't contain brackets
    int end = start;
    int depth = 0;
    do {
      char c = config.charAt(end++);
      if (c == '[') depth++;
      if (c == ']') depth--;
    } while (depth > 0);

    String list =
        "[\n" + String.join(",\n", cameras.stream().map(c -> toJson(c)).toList()) + "\n  ]";
    if (config.contains("\r\n")) {
      list = list.replace("\n", "\r\n");
    }
    return config.substring(0, start) + list + config.substring(end);
  }

  private static String toJson(RobotCamera camera) {
    Transform3d mounting = camera.robotToCamera();
    Rotation3d rotation = mounting.getRotation();
    // AdvantageScope applies these one after another around fixed axes, like WPILib's Rotation3d
    List<String> rotations =
        List.of(
            rotation("x", rotation.getX()),
            rotation("y", rotation.getY()),
            rotation("z", rotation.getZ()));
    return """
            {
              "name": "%s",
              "rotations": [
                %s
              ],
              "position": [%s, %s, %s],
              "resolution": [%d, %d],
              "fov": %s
            }"""
        .formatted(
            camera.name(),
            String.join(",\n    ", rotations),
            number(mounting.getX()),
            number(mounting.getY()),
            number(mounting.getZ()),
            camera.model().widthPixels(),
            camera.model().heightPixels(),
            number(camera.model().horizontalFovDeg()))
        .indent(4)
        .stripTrailing();
  }

  private static String rotation(String axis, double radians) {
    return "{ \"axis\": \"%s\", \"degrees\": %s }".formatted(axis, number(Math.toDegrees(radians)));
  }

  /** Rounded so float error doesn't show up, without trailing zeros. */
  private static String number(double value) {
    return BigDecimal.valueOf(value)
        .setScale(4, RoundingMode.HALF_UP)
        .stripTrailingZeros()
        .toPlainString();
  }
}
