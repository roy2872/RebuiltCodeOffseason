package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.camera.RobotCamera;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;

/** The cameras AdvantageScope shows must be where the code says they are. */
class AdvantageScopeConfigTest {
  private static final Path CONFIG = Path.of("ascope_assets/Robot_Rebuilt/config.json");

  @Test
  void everyCameraIsWhereTheCodeSaysItIs() throws IOException {
    List<RobotCamera> cameras = AdvantageScopeConfig.cameras();
    assertTrue(cameras.contains(VisionConstants.Cameras.TSACHI));
    assertTrue(cameras.contains(VisionConstants.Cameras.FUEL));

    String original = Files.readString(CONFIG);
    JsonNode before = new ObjectMapper().readTree(original);
    JsonNode after =
        new ObjectMapper().readTree(AdvantageScopeConfig.withCameras(original, cameras));
    // Nothing else changes
    assertEquals(before.get("components"), after.get("components"));
    assertEquals(before.get("rotations"), after.get("rotations"));

    JsonNode written = after.get("cameras");
    assertEquals(cameras.size(), written.size());
    for (int i = 0; i < cameras.size(); i++) {
      RobotCamera camera = cameras.get(i);
      JsonNode json = written.get(i);
      assertEquals(camera.name(), json.get("name").asText());
      assertEquals(camera.robotToCamera().getX(), json.get("position").get(0).asDouble(), 1e-3);
      assertEquals(camera.robotToCamera().getY(), json.get("position").get(1).asDouble(), 1e-3);
      assertEquals(camera.robotToCamera().getZ(), json.get("position").get(2).asDouble(), 1e-3);

      // Put together the way AdvantageScope does it
      Rotation3d rotation = Rotation3d.kZero;
      for (JsonNode step : json.get("rotations")) {
        double radians = Math.toRadians(step.get("degrees").asDouble());
        String axis = step.get("axis").asText();
        rotation =
            rotation.rotateBy(
                new Rotation3d(
                    axis.equals("x") ? radians : 0,
                    axis.equals("y") ? radians : 0,
                    axis.equals("z") ? radians : 0));
      }
      double error = rotation.minus(camera.robotToCamera().getRotation()).getAngle();
      assertEquals(0.0, error, 1e-3, camera.name());
    }
  }
}
