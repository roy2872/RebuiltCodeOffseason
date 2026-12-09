package frc.robot.canbus;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.can.CanBusInputs;
import frc.lib.can.CanBusMonitor;
import frc.lib.can.CanDeviceRegistry;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.conduit.ConduitApi;

/**
 * Runs a {@link CanBusMonitor} for every bus in {@link CanTopology}. Faults show as Alerts (in
 * Elastic) and are logged under "CAN/". Call {@link #periodic()} once per loop after the subsystems
 * ran.
 */
public final class CanHealth {
  public static final CanHealth mInstance = new CanHealth();

  /** Reading a bus's status takes a moment, so read it only every this many loops. */
  private static final int STATUS_READ_PERIOD_LOOPS = 10;

  /** The PDH reads about 0 V input when it isn't answering. */
  private static final double PDH_CONNECTED_MIN_VOLTS = 2.0;

  private final List<CanBusMonitor> monitors = new ArrayList<>();
  private final Alert topologyAlert = new Alert("", AlertType.kError);

  private CanHealth() {
    List<String> problems = CanTopology.validate();
    topologyAlert.setText(
        "CanTopology is wrong, CAN diagnosis may mislead: " + String.join("; ", problems));
    topologyAlert.set(!problems.isEmpty());

    // The PDH has no IO of its own; AdvantageKit already reads it
    CanDeviceRegistry.register(
        Ports.PDH.bus.busName(),
        Ports.PDH.id,
        Constants.currentMode == Constants.Mode.REAL
            ? () -> ConduitApi.getInstance().getPDPVoltage() > PDH_CONNECTED_MIN_VOLTS
            : () -> true);

    CanTopology.CHAINS.forEach(
        (bus, chain) -> {
          List<CanBusMonitor.Device> devices =
              chain.stream()
                  .map(port -> new CanBusMonitor.Device(port.name(), port.id, port.type.name()))
                  .toList();
          CanBusMonitor.StatusReader reader =
              Constants.currentMode == Constants.Mode.REAL ? phoenixStatusReader(bus) : null;
          monitors.add(new CanBusMonitor(bus.busName(), devices, reader));
        });
  }

  public void periodic() {
    for (CanBusMonitor monitor : monitors) {
      monitor.periodic();
    }
  }

  private static CanBusMonitor.StatusReader phoenixStatusReader(CanBusId bus) {
    CanBusInputs last = new CanBusInputs();
    int[] loops = {0};
    return inputs -> {
      if (loops[0]++ % STATUS_READ_PERIOD_LOOPS == 0) {
        var status = bus.phoenixBus.getStatus();
        last.statusValid = true;
        last.statusOk = status.Status.isOK();
        last.status = status.Status.getName();
        last.utilization = status.BusUtilization;
        last.busOffCount = status.BusOffCount;
        last.txFullCount = status.TxFullCount;
        last.receiveErrorCount = status.REC;
        last.transmitErrorCount = status.TEC;
      }
      inputs.statusValid = last.statusValid;
      inputs.statusOk = last.statusOk;
      inputs.status = last.status;
      inputs.utilization = last.utilization;
      inputs.busOffCount = last.busOffCount;
      inputs.txFullCount = last.txFullCount;
      inputs.receiveErrorCount = last.receiveErrorCount;
      inputs.transmitErrorCount = last.transmitErrorCount;
    };
  }
}
