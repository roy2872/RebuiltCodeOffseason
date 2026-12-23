package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class SwerveUtilsTest {
  private static void assertSnaps(double expectedDegrees, double yawDegrees) {
    assertEquals(expectedDegrees, SwerveUtils.getClosestDiagonalAngle(yawDegrees), 1e-9);
  }

  @Test
  void snapsToTheNearestDiagonal() {
    assertSnaps(45, 10);
    assertSnaps(45, 80);
    assertSnaps(135, 100);
    assertSnaps(225, 200);
    assertSnaps(315, 350);
  }

  @Test
  void handlesNegativeAndMultiTurnYaw() {
    assertSnaps(315, -10);
    assertSnaps(225, -100);
    assertSnaps(45, 370);
    assertSnaps(315, -730);
  }
}
