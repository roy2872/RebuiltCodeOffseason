package frc.lib.can;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.can.CanChainDiagnoser.Finding;
import frc.lib.can.CanChainDiagnoser.Kind;
import java.util.List;
import org.junit.jupiter.api.Test;

class CanChainDiagnoserTest {
  /** Chain of 6 devices; 'X' = lost, '.' = talking, '?' = unknown (no source). */
  private static List<Finding> diagnose(String chain) {
    return diagnose(chain, false);
  }

  private static List<Finding> diagnose(String chain, boolean neverSeen) {
    int n = chain.length();
    boolean[] known = new boolean[n];
    boolean[] lost = new boolean[n];
    boolean[] never = new boolean[n];
    for (int i = 0; i < n; i++) {
      known[i] = chain.charAt(i) != '?';
      lost[i] = chain.charAt(i) == 'X';
      never[i] = neverSeen && lost[i];
    }
    return CanChainDiagnoser.diagnose(known, lost, never);
  }

  @Test
  void nothingLost() {
    assertTrue(diagnose("......").isEmpty());
  }

  @Test
  void deviceInMiddleLostAloneIsPowerOrDevice() {
    List<Finding> findings = diagnose("..X...");
    assertEquals(1, findings.size());
    assertEquals(Kind.DEVICES_LOST, findings.get(0).kind());
    assertEquals(List.of(2), findings.get(0).lost());
  }

  @Test
  void deviceAndEverythingAfterLostIsBreak() {
    List<Finding> findings = diagnose("...XXX");
    assertEquals(1, findings.size());
    Finding finding = findings.get(0);
    assertEquals(Kind.CHAIN_BREAK, finding.kind());
    assertEquals(3, finding.firstLost());
    assertEquals(2, finding.lastGoodBefore());
    assertEquals(List.of(3, 4, 5), finding.lost());
  }

  @Test
  void onlyLastDeviceLostIsAmbiguous() {
    List<Finding> findings = diagnose(".....X");
    assertEquals(1, findings.size());
    assertEquals(Kind.END_DEVICE_LOST, findings.get(0).kind());
  }

  @Test
  void everythingLostIsWholeBus() {
    List<Finding> findings = diagnose("XXXXXX");
    assertEquals(1, findings.size());
    assertEquals(Kind.WHOLE_BUS_DOWN, findings.get(0).kind());
    assertEquals(-1, findings.get(0).lastGoodBefore());
  }

  @Test
  void separateFaultsAreReportedSeparately() {
    List<Finding> findings = diagnose(".X..XX");
    assertEquals(2, findings.size());
    assertEquals(Kind.DEVICES_LOST, findings.get(0).kind());
    assertEquals(Kind.CHAIN_BREAK, findings.get(1).kind());
    assertEquals(4, findings.get(1).firstLost());
  }

  @Test
  void neighboursLostTogetherInMiddleAreStillPower() {
    List<Finding> findings = diagnose(".XX...");
    assertEquals(1, findings.size());
    assertEquals(Kind.DEVICES_LOST, findings.get(0).kind());
    assertEquals(List.of(1, 2), findings.get(0).lost());
  }

  @Test
  void unknownDevicesAreSkipped() {
    // The unknown last device says nothing, so 3 and 4 lost is still a break after 2
    List<Finding> findings = diagnose("...XX?");
    assertEquals(1, findings.size());
    assertEquals(Kind.CHAIN_BREAK, findings.get(0).kind());

    // An unknown device between talking ones doesn't hide that the chain continues
    findings = diagnose(".X?...");
    assertEquals(Kind.DEVICES_LOST, findings.get(0).kind());

    // Break right after an unknown device: last known good one is before it
    findings = diagnose("..?XXX");
    assertEquals(1, findings.get(0).lastGoodBefore());
  }

  @Test
  void noKnownDevicesGivesNothing() {
    assertTrue(diagnose("??????").isEmpty());
  }

  @Test
  void sinceBootFlag() {
    assertTrue(diagnose("..X...", true).get(0).sinceBoot());
    assertFalse(diagnose("..X...", false).get(0).sinceBoot());
  }
}
