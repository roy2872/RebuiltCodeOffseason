package frc.lib.can;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class CanBusMonitorTest {
  private static final String BUS = "testbus";
  private final boolean[] talking = {true, true, true, true};
  private CanBusMonitor monitor;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    CanDeviceRegistry.clear();
    for (int i = 0; i < talking.length; i++) {
      int index = i;
      CanDeviceRegistry.register(BUS, 10 + i, () -> talking[index]);
    }
    monitor =
        new CanBusMonitor(
            BUS,
            List.of(
                new CanBusMonitor.Device("A", 10, "T"),
                new CanBusMonitor.Device("B", 11, "T"),
                new CanBusMonitor.Device("C", 12, "T"),
                new CanBusMonitor.Device("D", 13, "T")),
            null);
  }

  @AfterEach
  void tearDown() {
    CanDeviceRegistry.clear();
    SimHooks.resumeTiming();
  }

  private void run(double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      SimHooks.stepTiming(0.02);
      monitor.periodic();
    }
  }

  @Test
  void breakIsReportedAfterBootGraceAndClearsIntoHistory() {
    run(CanBusMonitor.BOOT_GRACE_SECONDS + 0.5);
    assertTrue(monitor.getActiveFaults().isEmpty());

    // C and D drop out a few loops apart, as devices behind a break do
    talking[2] = false;
    run(0.06);
    talking[3] = false;
    run(1.0);
    List<String> faults = monitor.getActiveFaults();
    assertEquals(1, faults.size());
    assertTrue(faults.get(0).contains("wire break between B (11) and C (12)"), faults.get(0));

    talking[2] = true;
    talking[3] = true;
    run(CanBusMonitor.RECOVERED_AFTER_SECONDS + 0.5);
    assertTrue(monitor.getActiveFaults().isEmpty());
    assertEquals(1, monitor.getHistory().size());
    assertEquals(1, monitor.getHistory().values().iterator().next());
  }

  @Test
  void briefFlickerStillGoesIntoHistory() {
    run(CanBusMonitor.BOOT_GRACE_SECONDS + 0.5);
    for (int flicker = 0; flicker < 3; flicker++) {
      talking[1] = false;
      run(0.2); // a short dropout, still counts as lost until it answers steadily again
      talking[1] = true;
      run(CanBusMonitor.RECOVERED_AFTER_SECONDS + 0.5);
    }
    assertTrue(monitor.getActiveFaults().isEmpty());
    var history = monitor.getHistory();
    assertEquals(1, history.size());
    String text = history.keySet().iterator().next();
    assertTrue(text.contains("B (11) lost but devices after it still talk"), text);
    assertEquals(3, history.get(text));
  }

  @Test
  void flickeringDeviceDoesNotHideOtherFaults() {
    // A is gone for good, D answers only now and then (like a SPARK behind a bad connector)
    talking[0] = false;
    for (int i = 0; i < 400; i++) {
      talking[3] = i % 12 == 0;
      SimHooks.stepTiming(0.02);
      monitor.periodic();
    }
    List<String> faults = monitor.getActiveFaults();
    assertTrue(faults.stream().anyMatch(f -> f.contains("A (10) lost")), faults.toString());
    assertTrue(faults.stream().anyMatch(f -> f.contains("D (13)")), faults.toString());
  }

  @Test
  void nothingReportedDuringBootGrace() {
    talking[0] = false;
    run(CanBusMonitor.BOOT_GRACE_SECONDS - 0.5);
    assertTrue(monitor.getActiveFaults().isEmpty());
    run(1.0);
    assertTrue(monitor.getActiveFaults().get(0).contains("never seen since boot"));
  }
}
