package frc.lib.can;

import org.littletonrobotics.junction.AutoLog;

/** Everything the CAN health monitor reads for one bus, logged so the diagnosis replays. */
@AutoLog
public class CanBusInputs {
  /** Per device, in chain order: whether the device is talking right now. */
  public boolean[] connected = new boolean[0];

  /** Per device, in chain order: whether any IO reports this device's connection. */
  public boolean[] hasSource = new boolean[0];

  public boolean brownedOut = false;

  /** Whether the bus status below was read (only Phoenix buses on a real robot have one). */
  public boolean statusValid = false;

  public boolean statusOk = true;
  public String status = "";
  public double utilization = 0.0;
  public int busOffCount = 0;
  public int txFullCount = 0;

  /**
   * Receive and transmit error counters. Above 96 the bus is in trouble, at 255 it goes bus-off.
   */
  public int receiveErrorCount = 0;

  public int transmitErrorCount = 0;
}
