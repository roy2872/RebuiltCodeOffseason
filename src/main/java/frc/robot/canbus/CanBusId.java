package frc.robot.canbus;

import com.ctre.phoenix6.CANBus;

/**
 * The robot's CAN buses. The roboRIO has one; SystemCore has several, so moving to it means adding
 * entries here and setting each device's bus in {@link Ports}. Vendor bus naming lives only here.
 */
public enum CanBusId {
  // Must not use Constants: Constants loads the drive, which reads Ports, which loads this
  RIO(new CANBus());

  /** The bus as Phoenix sees it, also used to read the bus's status. */
  public final CANBus phoenixBus;

  CanBusId(CANBus phoenixBus) {
    this.phoenixBus = phoenixBus;
  }

  /** Bus name as Phoenix and the CAN health monitor name it. */
  public String busName() {
    return phoenixBus.getName();
  }
}
