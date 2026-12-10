package frc.lib.can;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.can.CanChainDiagnoser.Finding;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.Logger;

/**
 * Watches one CAN bus: notices devices dropping out, says where the problem is (see {@link
 * CanChainDiagnoser}) as Alerts, and remembers faults that fixed themselves, since a loose
 * connector usually works again by the time someone looks.
 *
 * <p>Call {@link #periodic()} once per loop, after the subsystems have updated their inputs.
 */
public class CanBusMonitor {
  /** A device on the chain. */
  public record Device(String name, int id, String type) {
    @Override
    public String toString() {
      return name + " (" + id + ")";
    }
  }

  /** Reads the bus's own status (utilization, error counters) into the inputs. */
  public interface StatusReader {
    void read(CanBusInputs inputs);
  }

  /** How long a device must be silent before it counts as lost. */
  static final double LOST_AFTER_SECONDS = 0.1;

  /**
   * How long a lost device must answer without a break before it counts as back. A device behind a
   * bad connector answers now and then; without this it would flip between lost and back every few
   * loops.
   */
  static final double RECOVERED_AFTER_SECONDS = 1.0;

  /**
   * Longest the diagnosis may wait for things to settle. Without it, something that keeps changing
   * would keep every fault from being reported.
   */
  static final double MAX_SETTLE_WAIT_SECONDS = 1.0;

  /**
   * How long the set of lost devices must stay the same before it is diagnosed. Devices behind a
   * break don't all time out in the same loop.
   */
  static final double SETTLE_SECONDS = 0.3;

  /** Devices are still booting this long after the code starts, so nothing is reported yet. */
  static final double BOOT_GRACE_SECONDS = 3.0;

  /** A brownout drops devices for reasons that aren't CAN faults, so pause this long after one. */
  static final double BROWNOUT_HOLD_SECONDS = 1.5;

  /** CAN error counters above this mean the bus is struggling (it goes bus-off at 255). */
  static final int ERROR_COUNTER_WARNING = 96;

  private final String busName;
  private final List<Device> chain;
  private final StatusReader statusReader;
  private final CanBusInputsAutoLogged inputs = new CanBusInputsAutoLogged();

  private final double[] lastConnectedTime;
  private final double[] connectedSince;
  private final boolean[] everSeen;
  private final boolean[] lost;
  private final int[] dropoutCounts;
  private double startTime = Double.NaN;
  private double lastBrownoutTime = Double.NEGATIVE_INFINITY;
  private double lastChangeTime = Double.NEGATIVE_INFINITY;
  private double lastPublishTime = Double.NEGATIVE_INFINITY;

  // Everything lost during the current fault, so short flickers are still diagnosed
  private final boolean[] episodeLost;
  private boolean episodeActive = false;
  private boolean episodePublished = false;

  private Set<String> activeKeys = new HashSet<>();
  private final Map<String, Alert> activeAlerts = new HashMap<>();
  private final Map<String, Integer> historyCounts = new LinkedHashMap<>();
  private final Map<String, String> historyText = new HashMap<>();
  private final Map<String, Alert> historyAlerts = new HashMap<>();

  private boolean wasDsAttached = false;
  private boolean wasEnabled = false;
  private int busOffBaseline = -1;
  private final Alert statusAlert = new Alert("", AlertType.kError);
  private final Alert errorCounterAlert = new Alert("", AlertType.kWarning);
  private final Alert busOffAlert = new Alert("", AlertType.kWarning);
  private final Alert unmonitoredAlert = new Alert("", AlertType.kInfo);

  /**
   * @param busName Bus name as Phoenix names it ("rio" for the roboRIO's bus).
   * @param chain Devices in wiring order, from the controller to the far-end terminator.
   * @param statusReader Reads the bus status, or null if this bus has none.
   */
  public CanBusMonitor(String busName, List<Device> chain, StatusReader statusReader) {
    this.busName = CanDeviceRegistry.normalizeBus(busName);
    this.chain = List.copyOf(chain);
    this.statusReader = statusReader;
    int n = chain.size();
    lastConnectedTime = new double[n];
    connectedSince = new double[n];
    java.util.Arrays.fill(connectedSince, Double.NaN);
    everSeen = new boolean[n];
    lost = new boolean[n];
    dropoutCounts = new int[n];
    episodeLost = new boolean[n];
    inputs.connected = new boolean[n];
    inputs.hasSource = new boolean[n];
  }

  public String getBusName() {
    return busName;
  }

  /** Text of the faults currently reported. */
  public List<String> getActiveFaults() {
    return activeKeys.stream().map(activeAlerts::get).map(Alert::getText).sorted().toList();
  }

  /** Faults seen since boot, with how many times each happened. */
  public Map<String, Integer> getHistory() {
    Map<String, Integer> history = new LinkedHashMap<>();
    historyCounts.forEach((key, count) -> history.put(historyText.get(key), count));
    return history;
  }

  public void periodic() {
    readInputs();
    String prefix = "CAN/" + busName;
    Logger.processInputs(prefix, inputs);

    int n = chain.size();
    if (inputs.connected.length != n || inputs.hasSource.length != n) {
      // Only happens replaying a log made with a different chain
      return;
    }

    double now = Logger.getTimestamp() / 1e6;
    if (Double.isNaN(startTime)) {
      startTime = now;
    }
    if (inputs.brownedOut) {
      lastBrownoutTime = now;
    }
    boolean paused =
        now - startTime < BOOT_GRACE_SECONDS || now - lastBrownoutTime < BROWNOUT_HOLD_SECONDS;

    updateLost(now, paused);
    updateEpisode(paused);
    boolean settled = now - lastChangeTime >= SETTLE_SECONDS;
    boolean waitedTooLong = now - lastPublishTime >= MAX_SETTLE_WAIT_SECONDS;
    if (!paused && (settled || waitedTooLong)) {
      publish(diagnose(lost));
      lastPublishTime = now;
    }

    repeatToDriverStationWhenNeeded();
    updateBusStatusAlerts();
    updateUnmonitoredAlert(paused);

    List<String> lostNames = new ArrayList<>();
    for (int i = 0; i < n; i++) {
      if (lost[i]) {
        lostNames.add(chain.get(i).toString());
      }
    }
    Logger.recordOutput(prefix + "/LostDevices", lostNames.toArray(String[]::new));
    Logger.recordOutput(prefix + "/DropoutCounts", dropoutCounts.clone());
    Logger.recordOutput(
        prefix + "/Faults",
        activeKeys.stream().map(activeAlerts::get).map(Alert::getText).toArray(String[]::new));
    Logger.recordOutput(
        prefix + "/History",
        historyCounts.entrySet().stream()
            .map(e -> e.getValue() + "x " + historyText.get(e.getKey()))
            .toArray(String[]::new));
  }

  private void readInputs() {
    for (int i = 0; i < chain.size(); i++) {
      BooleanSupplier source = CanDeviceRegistry.get(busName, chain.get(i).id());
      inputs.hasSource[i] = source != null;
      inputs.connected[i] = source != null && source.getAsBoolean();
    }
    inputs.brownedOut = RobotController.isBrownedOut();
    inputs.statusValid = false;
    if (statusReader != null) {
      statusReader.read(inputs);
    }
  }

  private void updateLost(double now, boolean paused) {
    for (int i = 0; i < chain.size(); i++) {
      if (inputs.connected[i]) {
        lastConnectedTime[i] = now;
        everSeen[i] = true;
        if (Double.isNaN(connectedSince[i])) {
          connectedSince[i] = now;
        }
      } else {
        connectedSince[i] = Double.NaN;
      }
      double silentSince = everSeen[i] ? lastConnectedTime[i] : startTime;
      boolean isLost;
      if (!inputs.hasSource[i]) {
        isLost = false;
      } else if (lost[i]) {
        // Stays lost until it has answered steadily for a while
        isLost =
            Double.isNaN(connectedSince[i]) || now - connectedSince[i] < RECOVERED_AFTER_SECONDS;
      } else {
        isLost = !inputs.connected[i] && now - silentSince >= LOST_AFTER_SECONDS;
      }
      if (isLost != lost[i]) {
        lastChangeTime = now;
        if (isLost && everSeen[i] && !paused) {
          dropoutCounts[i]++;
        }
      }
      lost[i] = isLost;
    }
  }

  /**
   * Collects every device lost while a fault lasts. A flicker can be over before it settles; when
   * it ends without having been reported, it is diagnosed from everything that dropped out and goes
   * into the history.
   */
  private void updateEpisode(boolean paused) {
    if (paused) {
      // A brownout or boot drops devices for reasons that aren't CAN faults
      episodeActive = false;
      java.util.Arrays.fill(episodeLost, false);
      return;
    }
    boolean anyLost = false;
    for (int i = 0; i < lost.length; i++) {
      if (lost[i]) {
        anyLost = true;
        episodeLost[i] = true;
      }
    }
    if (anyLost && !episodeActive) {
      episodeActive = true;
      episodePublished = false;
    } else if (!anyLost && episodeActive) {
      if (!episodePublished) {
        for (Finding finding : diagnose(episodeLost)) {
          addToHistory(key(finding), describe(finding) + " (brief)");
        }
      }
      episodeActive = false;
      java.util.Arrays.fill(episodeLost, false);
    }
  }

  private List<Finding> diagnose(boolean[] lostDevices) {
    boolean[] neverSeen = new boolean[chain.size()];
    for (int i = 0; i < neverSeen.length; i++) {
      neverSeen[i] = !everSeen[i];
    }
    return CanChainDiagnoser.diagnose(inputs.hasSource, lostDevices, neverSeen);
  }

  private void publish(List<Finding> findings) {
    Set<String> keys = new HashSet<>();
    for (Finding finding : findings) {
      String key = key(finding);
      String text = describe(finding);
      keys.add(key);
      if (!activeKeys.contains(key)) {
        addToHistory(key, text);
        // Also on the Driver Station console and in its log, where the drive team looks
        DriverStation.reportError(text, false);
      }
      Alert alert = activeAlerts.computeIfAbsent(key, k -> new Alert("", AlertType.kError));
      alert.setText(text);
    }
    if (!findings.isEmpty() && episodeActive) {
      episodePublished = true;
    }
    for (String key : activeKeys) {
      if (!keys.contains(key)) {
        DriverStation.reportWarning(
            "CAN " + busName + " OK again: " + activeAlerts.get(key).getText(), false);
      }
    }
    activeKeys = keys;
    activeAlerts.forEach((key, alert) -> alert.set(activeKeys.contains(key)));

    // Faults that fixed themselves stay up as warnings, so a loose wire isn't forgotten
    historyCounts.forEach(
        (key, count) -> {
          Alert alert = historyAlerts.computeIfAbsent(key, k -> new Alert("", AlertType.kWarning));
          alert.setText(
              "CAN "
                  + busName
                  + " now OK, but happened "
                  + count
                  + "x since boot: "
                  + historyText.get(key));
          alert.set(!activeKeys.contains(key));
        });
  }

  /**
   * Faults found at boot may be printed before the Driver Station connects, and a console line
   * scrolls away. So current faults are printed again when the DS connects and when the robot is
   * enabled.
   */
  private void repeatToDriverStationWhenNeeded() {
    boolean dsAttached = DriverStation.isDSAttached();
    boolean enabled = DriverStation.isEnabled();
    if ((dsAttached && !wasDsAttached) || (enabled && !wasEnabled)) {
      for (String fault : getActiveFaults()) {
        DriverStation.reportError(fault, false);
      }
    }
    wasDsAttached = dsAttached;
    wasEnabled = enabled;
  }

  private void addToHistory(String key, String text) {
    historyCounts.merge(key, 1, Integer::sum);
    historyText.put(key, text);
  }

  private String key(Finding finding) {
    String ids =
        finding.lost().stream()
            .map(i -> String.valueOf(chain.get(i).id()))
            .collect(Collectors.joining(","));
    return finding.kind() + ":" + ids;
  }

  private String names(List<Integer> indices) {
    return indices.stream().map(i -> chain.get(i).toString()).collect(Collectors.joining(", "));
  }

  private String before(Finding finding) {
    return finding.lastGoodBefore() < 0
        ? "the " + busName + " controller port"
        : chain.get(finding.lastGoodBefore()).toString();
  }

  /** Says what is wrong and where, in words the pit crew can act on. */
  String describe(Finding finding) {
    String bus = "CAN " + busName + ": ";
    Device first = chain.get(finding.firstLost());
    String text =
        switch (finding.kind()) {
          case WHOLE_BUS_DOWN ->
              bus
                  + "ALL devices lost. Check the wire from the controller to "
                  + first
                  + ", a short between CAN high and low, or the controller's CAN port";
          case CHAIN_BREAK ->
              bus
                  + "wire break between "
                  + before(finding)
                  + " and "
                  + first
                  + ", "
                  + finding.lost().size()
                  + " devices after it lost ("
                  + names(finding.lost())
                  + ")";
          case END_DEVICE_LOST ->
              bus
                  + first
                  + " lost. It is last on the chain, so it is either dead/unpowered or the wire from "
                  + before(finding)
                  + " to it is broken";
          case DEVICES_LOST ->
              finding.lost().size() == 1
                  ? bus
                      + first
                      + " lost but devices after it still talk: power (breaker, wires) or the device itself, not the CAN wire"
                  : bus
                      + names(finding.lost())
                      + " lost but devices after them still talk: power (shared breaker?) or the devices, not the CAN wire";
        };
    if (finding.sinceBoot()) {
      text += " [never seen since boot: also check CAN ID and firmware]";
    }
    return text;
  }

  private void updateBusStatusAlerts() {
    if (!inputs.statusValid) {
      statusAlert.set(false);
      errorCounterAlert.set(false);
      return;
    }
    statusAlert.setText("CAN " + busName + " bus status: " + inputs.status);
    statusAlert.set(!inputs.statusOk);

    errorCounterAlert.setText(
        "CAN "
            + busName
            + " has many errors (RX "
            + inputs.receiveErrorCount
            + ", TX "
            + inputs.transmitErrorCount
            + "): loose connector, damaged wire, or missing/extra terminator");
    errorCounterAlert.set(
        inputs.receiveErrorCount > ERROR_COUNTER_WARNING
            || inputs.transmitErrorCount > ERROR_COUNTER_WARNING);

    if (busOffBaseline < 0) {
      busOffBaseline = inputs.busOffCount;
    }
    int busOffs = inputs.busOffCount - busOffBaseline;
    busOffAlert.setText(
        "CAN " + busName + " went bus-off " + busOffs + "x since boot: short or bad termination");
    busOffAlert.set(busOffs > 0);
  }

  private void updateUnmonitoredAlert(boolean paused) {
    List<String> unmonitored = new ArrayList<>();
    for (int i = 0; i < chain.size(); i++) {
      if (!inputs.hasSource[i]) {
        unmonitored.add(chain.get(i).toString());
      }
    }
    unmonitoredAlert.setText(
        "CAN "
            + busName
            + ": not watched (no code reports them): "
            + String.join(", ", unmonitored));
    unmonitoredAlert.set(!paused && !unmonitored.isEmpty());
  }
}
