package frc.lib.can;

import java.util.ArrayList;
import java.util.List;

/**
 * Works out where a CAN problem is from which devices on a chain are lost.
 *
 * <p>A CAN bus is one wire pair daisy-chained through every device, from the controller (roboRIO,
 * later a SystemCore port) to a terminator at the far end. TalonFX, SPARK MAX, CANcoder and PDH
 * pass the CAN wires through even when they have no power, so:
 *
 * <ul>
 *   <li>A device that drops out while devices after it still talk lost power or failed itself. The
 *       CAN wire is fine.
 *   <li>A device that drops out together with every device after it means the CAN wire (or a
 *       connector) is broken just before it.
 *   <li>Everything dropping out means the problem is at the controller end, or the bus is shorted.
 * </ul>
 *
 * <p>Pure logic, no hardware, so it can be unit tested.
 */
public final class CanChainDiagnoser {
  public enum Kind {
    /** Every known device is lost. */
    WHOLE_BUS_DOWN,
    /** A device and everything after it is lost: the wire is broken before {@code firstLost}. */
    CHAIN_BREAK,
    /**
     * Only the last known device is lost. A dead device and a break just before it look the same
     * there.
     */
    END_DEVICE_LOST,
    /** Devices are lost but the chain still works after them: power or the devices themselves. */
    DEVICES_LOST
  }

  /**
   * One problem found on the chain. Indices are positions in the chain.
   *
   * @param kind What kind of problem.
   * @param lost Lost devices this finding covers, in chain order (only devices with a source).
   * @param lastGoodBefore Last talking device before the lost ones, or -1 for the controller.
   * @param sinceBoot True if none of the lost devices was ever seen since boot.
   */
  public record Finding(Kind kind, List<Integer> lost, int lastGoodBefore, boolean sinceBoot) {
    public int firstLost() {
      return lost.get(0);
    }
  }

  private CanChainDiagnoser() {}

  /**
   * Diagnoses one chain. All arrays are per device, in chain order, and the same length.
   *
   * @param known Whether the device's connection is reported at all. Unknown devices are skipped:
   *     they are no evidence either way.
   * @param lost Whether the device is lost.
   * @param neverSeen Whether the device was never seen since boot.
   * @return Findings in chain order; empty when nothing is lost.
   */
  public static List<Finding> diagnose(boolean[] known, boolean[] lost, boolean[] neverSeen) {
    List<Integer> knownIndices = new ArrayList<>();
    for (int i = 0; i < known.length; i++) {
      if (known[i]) {
        knownIndices.add(i);
      }
    }

    List<Finding> findings = new ArrayList<>();
    if (knownIndices.isEmpty()) {
      return findings;
    }

    // Walk the known devices, collecting runs of lost ones
    int k = 0;
    while (k < knownIndices.size()) {
      if (!lost[knownIndices.get(k)]) {
        k++;
        continue;
      }
      int runStart = k;
      while (k < knownIndices.size() && lost[knownIndices.get(k)]) {
        k++;
      }
      List<Integer> run = new ArrayList<>(knownIndices.subList(runStart, k));
      boolean reachesEnd = k == knownIndices.size();
      int before = runStart == 0 ? -1 : knownIndices.get(runStart - 1);

      Kind kind;
      if (reachesEnd && runStart == 0) {
        kind = Kind.WHOLE_BUS_DOWN;
      } else if (reachesEnd && run.size() >= 2) {
        kind = Kind.CHAIN_BREAK;
      } else if (reachesEnd) {
        kind = Kind.END_DEVICE_LOST;
      } else {
        kind = Kind.DEVICES_LOST;
      }

      boolean sinceBoot = true;
      for (int index : run) {
        sinceBoot &= neverSeen[index];
      }
      findings.add(new Finding(kind, run, before, sinceBoot));
    }
    return findings;
  }
}
