package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Loads the real tables from src/main/deploy, so a broken CSV is caught before it is deployed. */
class TableLoaderTest {
  @BeforeAll
  static void initialize() {
    HAL.initialize(500, 0);
  }

  @Test
  void hubTableGivesAPlausibleShotAtEveryDistance() {
    NestedInterpolatingTreeMap<Double, Translation3d> table =
        TableLoader.loadFromCSV("hubSolutions.csv");
    for (double distance = 1.0; distance <= 7.0; distance += 0.1) {
      for (double radialVelocity = -2.5; radialVelocity <= 2.5; radialVelocity += 0.25) {
        Translation3d shot = table.get(distance, radialVelocity);
        String where = "distance " + distance + ", radial velocity " + radialVelocity + ": " + shot;
        // x = ball speed [m/s], y = launch angle [deg], z = time of flight [s]
        assertTrue(shot.getX() > 3 && shot.getX() < 20, where);
        assertTrue(shot.getY() > 0 && shot.getY() < 90, where);
        assertTrue(shot.getZ() > 0 && shot.getZ() < 5, where);
      }
    }
  }

  @Test
  void fetchingTableNeedsMoreSpeedForLongerShots() {
    InterpolatingDoubleTreeMap table = TableLoader.loadDoubleMapFromCSV("fetchingSolutions.csv");
    assertTrue(table.get(1.0) > 0);
    assertTrue(table.get(3.0) > table.get(1.0));
    assertTrue(table.get(6.0) > table.get(3.0));
  }

  @Test
  void readsTheBallSpeedColumn() {
    // First row of the file. solutionVelocity, two columns earlier, is not the ball speed.
    assertEquals(3.48877, TableLoader.loadDoubleMapFromCSV("fetchingSolutions.csv").get(1.0), 1e-9);
  }

  @Test
  void missingFileGivesAnEmptyTable() {
    assertNull(TableLoader.loadFromCSV("noSuchFile.csv").get(2.0, 0.0));
    assertNull(TableLoader.loadDoubleMapFromCSV("noSuchFile.csv").get(2.0));
  }
}
