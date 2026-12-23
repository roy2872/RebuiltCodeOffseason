// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.lib.util;

import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.Timer;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import java.util.function.Supplier;
import org.ironmaple.simulation.SimulatedArena;

public class PhoenixUtil {
  /** Attempts to run the command until no error is produced. */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error.isOK()) break;
    }
  }

  /**
   * Refreshes signals like {@link BaseStatusSignal#refreshAll} but without printing an error to the
   * Driver Station for every signal of a missing device, every loop. The CAN health monitor reports
   * missing devices once, saying where on the bus the problem is.
   *
   * @return OK, or the first error among the signals.
   */
  public static StatusCode refreshQuietly(BaseStatusSignal... signals) {
    StatusCode result = StatusCode.OK;
    for (BaseStatusSignal signal : signals) {
      StatusCode status = ((StatusSignal<?>) signal).refresh(false).getStatus();
      if (result.isOK() && !status.isOK()) {
        result = status;
      }
    }
    return result;
  }

  public static double[] getSimulationOdometryTimeStamps() {
    final double[] odometryTimeStamps = new double[SimulatedArena.getSimulationSubTicksIn1Period()];
    for (int i = 0; i < odometryTimeStamps.length; i++) {
      odometryTimeStamps[i] =
          Timer.getFPGATimestamp() - 0.02 + i * SimulatedArena.getSimulationDt().in(Seconds);
    }

    return odometryTimeStamps;
  }

  // One thread for all motors keeps changes in order
  private static final Executor neutralModeExecutor =
      Executors.newSingleThreadExecutor(
          task -> {
            Thread thread = new Thread(task, "PhoenixNeutralMode");
            thread.setDaemon(true);
            return thread;
          });

  /**
   * Switches motors between brake and coast. That waits for each motor to answer, so it runs off
   * the main loop.
   */
  public static void setNeutralModeAsync(NeutralModeValue mode, TalonFX... motors) {
    neutralModeExecutor.execute(
        () -> {
          for (TalonFX motor : motors) {
            tryUntilOk(5, () -> motor.setNeutralMode(mode, 0.25));
          }
        });
  }
}
