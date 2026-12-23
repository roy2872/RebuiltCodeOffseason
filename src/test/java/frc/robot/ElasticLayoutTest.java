package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.util.power.PowerManager;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/** Catches a renamed dashboard value, which would leave an empty box in the Elastic layout. */
class ElasticLayoutTest {
  @Test
  void everythingInTheLayoutIsPublished() throws IOException {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
    RobotContainer container = new RobotContainer();
    for (int i = 0; i < 5; i++) {
      SimHooks.stepTiming(0.02);
      container.updateSimulationInputs();
      CommandScheduler.getInstance().run();
      container.periodic();
      PowerManager.mInstance.periodic();
      SmartDashboard.updateValues();
    }

    JsonNode layout =
        new ObjectMapper()
            .readTree(new File(Filesystem.getDeployDirectory(), "elastic-layout.json"));
    // The simulated camera has the real one's name, so its values are covered too
    List<String> problems = new ArrayList<>();
    for (JsonNode tab : layout.get("tabs")) {
      for (JsonNode widget : tab.get("grid_layout").get("containers")) {
        String topic = widget.get("properties").get("topic").asText();
        JsonNode dataType = widget.get("properties").get("data_type");
        String type =
            NetworkTableInstance.getDefault()
                .getTopic(dataType == null ? topic + "/.type" : topic)
                .getTypeString();
        String expected = dataType == null ? "string" : dataType.asText();
        if (!type.equals(expected)) {
          problems.add(tab.get("name").asText() + ": " + topic + " is '" + type + "'");
        }
      }
    }
    assertEquals(List.of(), problems);
  }
}
