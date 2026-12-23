package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Setting who won auto by hand. */
class HubShiftSwitchesTest {
  private static HubShiftTracker tracker;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    // Only now: dashboard values made before the HAL starts carry the wrong clock's time
    tracker = HubShiftTracker.mInstance;
  }

  @Test
  void switchesReplaceTheFieldsGameData() {
    for (var station : new AllianceStationID[] {AllianceStationID.Red1, AllianceStationID.Blue1}) {
      shiftOne(station, "");
      press(false, false);
      assertFalse(tracker.getState().gameDataValid());

      // The winner's hub is the one inactive in shift 1
      press(true, false);
      assertTrue(tracker.getState().gameDataValid());
      assertFalse(tracker.isOurHubActive());

      // Pressing the other one while the first is still on
      press(true, true);
      assertTrue(tracker.isOurHubActive());
    }
  }

  @Test
  void theNextAutoClearsTheSwitches() {
    shiftOne(AllianceStationID.Red1, "B"); // We lost: active in shift 1
    press(true, false);
    assertFalse(tracker.isOurHubActive());

    SimHooks.stepTiming(0.02);
    tracker.onAutonomousInit();
    tracker.periodic();
    assertTrue(tracker.isOurHubActive());
  }

  private static void shiftOne(AllianceStationID station, String gameData) {
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setGameSpecificMessage(gameData);
    DriverStationSim.setMatchTime(120.0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  private static void press(boolean won, boolean lost) {
    SimHooks.stepTiming(0.02);
    tracker.setAutoResultNow(won, lost);
    tracker.periodic();
  }
}
