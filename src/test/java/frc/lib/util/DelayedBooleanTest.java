package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DelayedBooleanTest {
  @Test
  void turnsTrueOnlyAfterTheDelay() {
    DelayedBoolean delayed = new DelayedBoolean(0.0, 0.5);
    assertFalse(delayed.update(1.0, true));
    assertFalse(delayed.update(1.4, true));
    assertTrue(delayed.update(1.6, true));
  }

  @Test
  void turnsFalseImmediately() {
    DelayedBoolean delayed = new DelayedBoolean(0.0, 0.5);
    delayed.update(1.0, true);
    assertTrue(delayed.update(1.6, true));
    assertFalse(delayed.update(1.62, false));
  }

  @Test
  void aShortDropRestartsTheDelay() {
    // Homing relies on this: one moving sample means the mechanism is not stalled yet
    DelayedBoolean delayed = new DelayedBoolean(0.0, 0.5);
    delayed.update(1.0, true);
    delayed.update(1.4, false);
    assertFalse(delayed.update(1.42, true));
    assertFalse(delayed.update(1.8, true));
    assertTrue(delayed.update(2.0, true));
  }
}
