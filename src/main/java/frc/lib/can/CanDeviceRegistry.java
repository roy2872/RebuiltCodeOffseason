package frc.lib.can;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * Where each CAN device's IO tells the CAN health monitor whether it can currently hear that
 * device. IOs register when they are created; the monitor looks devices up by bus and CAN ID.
 *
 * <p>The supplier should read the IO's logged inputs (not the hardware), so it costs nothing to
 * call and returns the same answer during log replay.
 */
public final class CanDeviceRegistry {
  /** Name of the roboRIO's built-in CAN bus. */
  public static final String RIO_BUS = "rio";

  private static final Map<String, BooleanSupplier> sources = new HashMap<>();

  private CanDeviceRegistry() {}

  /**
   * Registers where to read whether a device is connected. Registering the same device again
   * replaces the earlier source.
   *
   * @param bus CAN bus name, as Phoenix names it. Empty or null means the roboRIO bus.
   * @param id CAN ID of the device.
   * @param connected True while the device is talking on the bus.
   */
  public static synchronized void register(String bus, int id, BooleanSupplier connected) {
    sources.put(key(bus, id), connected);
  }

  /** Gets a device's connection source, or null if no IO registered it. */
  public static synchronized BooleanSupplier get(String bus, int id) {
    return sources.get(key(bus, id));
  }

  /** Removes every source. Only for tests. */
  public static synchronized void clear() {
    sources.clear();
  }

  /** Bus names as used by this registry: Phoenix treats "" as the roboRIO bus too. */
  public static String normalizeBus(String bus) {
    return bus == null || bus.isEmpty() ? RIO_BUS : bus;
  }

  private static String key(String bus, int id) {
    return normalizeBus(bus) + ":" + id;
  }
}
