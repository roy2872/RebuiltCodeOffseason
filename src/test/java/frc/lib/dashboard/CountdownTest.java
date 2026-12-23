package frc.lib.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class CountdownTest {
  @Test
  void pulsesOnceShortlyBeforeTheEnd() {
    assertFalse(Countdown.isPulse(2.1, 2.0, 0.75));
    assertTrue(Countdown.isPulse(2.0, 2.0, 0.75));
    assertTrue(Countdown.isPulse(1.3, 2.0, 0.75));
    assertFalse(Countdown.isPulse(1.2, 2.0, 0.75));
    assertFalse(Countdown.isPulse(Double.POSITIVE_INFINITY, 2.0, 0.75));
  }

  @Test
  void showsOneDecimalOrDashes() {
    assertEquals("12.3", Countdown.format(12.34));
    assertEquals("--", Countdown.format(Double.POSITIVE_INFINITY));
  }
}
