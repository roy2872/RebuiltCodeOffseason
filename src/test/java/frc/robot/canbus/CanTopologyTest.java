package frc.robot.canbus;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.Test;

class CanTopologyTest {
  /** Fails the build when a device is added to Ports but not placed in the wiring order. */
  @Test
  void topologyMatchesPorts() {
    assertEquals(List.of(), CanTopology.validate());
  }
}
