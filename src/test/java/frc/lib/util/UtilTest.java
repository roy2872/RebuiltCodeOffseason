package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.units.Units;
import org.junit.jupiter.api.Test;

class UtilTest {
  @Test
  void epsilonEqualsAcceptsBothSidesOfTheTarget() {
    assertTrue(Util.epsilonEquals(10.0, 10.4, 0.5));
    assertTrue(Util.epsilonEquals(10.0, 9.6, 0.5));
    assertFalse(Util.epsilonEquals(10.0, 10.6, 0.5));
    assertFalse(Util.epsilonEquals(10.0, 9.4, 0.5));
  }

  @Test
  void epsilonEqualsConvertsAngleUnits() {
    assertTrue(
        Util.epsilonEquals(Units.Rotations.of(0.5), Units.Degrees.of(181), Units.Degrees.of(2)));
    assertFalse(
        Util.epsilonEquals(Units.Rotations.of(0.5), Units.Degrees.of(183), Units.Degrees.of(2)));
  }

  @Test
  void limitClampsToTheRange() {
    assertEquals(5.0, Util.limit(8.0, 5.0));
    assertEquals(-5.0, Util.limit(-8.0, 5.0));
    assertEquals(3.0, Util.limit(3.0, 5.0));
  }

  @Test
  void deadbandIgnoresSmallInputAndStillReachesFullOutput() {
    assertEquals(0.0, Util.handleDeadband(0.05, 0.1));
    assertEquals(0.0, Util.handleDeadband(-0.05, 0.1));
    assertEquals(1.0, Util.handleDeadband(1.0, 0.1), 1e-9);
    assertEquals(-1.0, Util.handleDeadband(-1.0, 0.1), 1e-9);
    // Starts from zero at the edge of the deadband, without a jump
    assertEquals(0.0, Util.handleDeadband(0.1001, 0.1), 1e-3);
  }
}
