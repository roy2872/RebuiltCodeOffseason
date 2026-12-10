package frc.robot.canbus;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * The physical wiring order of every CAN bus: from the controller's CAN port (roboRIO now, a
 * SystemCore port later) along the daisy chain to the terminator at the far end.
 *
 * <p>The CAN health monitor uses this order to say where a fault is: a device lost together with
 * everything after it means the wire just before it is broken, a device lost alone means power or
 * the device itself. So this list MUST match the real wiring. Update it whenever the CAN wiring
 * changes. Every device in {@link Ports} must appear once, in the chain of its own bus.
 *
 * <p>Tip: put the PDH (or another device that is always powered) last on each chain. The last
 * device is the one place where "dead device" and "broken wire" can't be told apart.
 */
public final class CanTopology {
  // TODO: PLACEHOLDER ORDER. Trace the real wiring on the robot and fix this list.
  private static final List<Ports> RIO_CHAIN =
      List.of(
          Ports.FR_DRIVE,
          Ports.FR_STEER,
          Ports.FR_ENCODER,
          Ports.INTAKE_DEPLOY,
          Ports.INTAKE_ROLLERS_MAIN,
          Ports.INTAKE_ROLLERS_FOLLOWER,
          Ports.FEEDER_ROLLERS_MAIN,
          Ports.SHOOTER_FOLLOWER_2,
          Ports.SHOOTER_FOLLOWER_3,
          Ports.BR_STEER,
          Ports.BR_DRIVE,
          Ports.BR_ENCODER,
          Ports.FEEDER_ROLLERS_FOLLOWER1,
          Ports.SHOOTER_FOLLOWER_1,
          Ports.SHOOTER_MAIN,
          Ports.FEEDER_ROLLERS_FOLLOWER2,
          Ports.BL_STEER,
          Ports.BL_DRIVE,
          Ports.BL_ENCODER,
          Ports.FL_STEER,
          Ports.FL_DRIVE,
          Ports.FL_ENCODER,
          Ports.HOOD,
          Ports.PDH);

  /** Each bus's devices in wiring order. Add a chain here for every new bus. */
  public static final Map<CanBusId, List<Ports>> CHAINS =
      new EnumMap<>(Map.of(CanBusId.RIO, RIO_CHAIN));

  private CanTopology() {}

  /**
   * Checks that every device in {@link Ports} is in exactly one chain, the one of its own bus.
   *
   * @return What is wrong; empty when the topology is valid.
   */
  public static List<String> validate() {
    List<String> problems = new ArrayList<>();
    Map<Ports, Integer> seen = new EnumMap<>(Ports.class);
    CHAINS.forEach(
        (bus, chain) -> {
          for (Ports port : chain) {
            seen.merge(port, 1, Integer::sum);
            if (port.bus != bus) {
              problems.add(port + " is in the " + bus + " chain but Ports puts it on " + port.bus);
            }
          }
        });
    for (Ports port : Ports.values()) {
      int count = seen.getOrDefault(port, 0);
      if (count == 0) {
        problems.add(port + " is missing from CanTopology");
      } else if (count > 1) {
        problems.add(port + " is in CanTopology " + count + " times");
      }
    }
    Map<String, Ports> ids = new java.util.HashMap<>();
    for (Ports port : Ports.values()) {
      Ports other = ids.put(port.bus + ":" + port.id, port);
      if (other != null) {
        problems.add(port + " and " + other + " share CAN ID " + port.id + " on " + port.bus);
      }
    }
    return problems;
  }
}
