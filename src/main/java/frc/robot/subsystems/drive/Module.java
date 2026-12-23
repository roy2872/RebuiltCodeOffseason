package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.can.CanDeviceRegistry;
import frc.robot.canbus.Ports;
import org.littletonrobotics.junction.Logger;

public class Module {
  /** CAN devices of each module (drive, steer, encoder), by module index. */
  private static final Ports[][] MODULE_PORTS = {
    {Ports.FL_DRIVE, Ports.FL_STEER, Ports.FL_ENCODER},
    {Ports.FR_DRIVE, Ports.FR_STEER, Ports.FR_ENCODER},
    {Ports.BL_DRIVE, Ports.BL_STEER, Ports.BL_ENCODER},
    {Ports.BR_DRIVE, Ports.BR_STEER, Ports.BR_ENCODER}
  };

  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;
  // private final SwerveModuleConstants<
  //         TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
  //     constants;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private final Alert turnEncoderDisconnectedAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};
  private double[] odometryTimestamps = new double[] {};

  public Module(ModuleIO io, int index
      // , SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      //     constants
      ) {
    this.io = io;
    this.index = index;
    // this.constants = constants;
    driveDisconnectedAlert =
        new Alert(
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            AlertType.kError);
    turnDisconnectedAlert =
        new Alert(
            "Disconnected turn motor on module " + Integer.toString(index) + ".", AlertType.kError);
    turnEncoderDisconnectedAlert =
        new Alert(
            "Disconnected turn encoder on module " + Integer.toString(index) + ".",
            AlertType.kError);

    // Lets the CAN health monitor see these devices
    Ports[] ports = MODULE_PORTS[index];
    CanDeviceRegistry.register(ports[0].bus.busName(), ports[0].id, () -> inputs.driveConnected);
    CanDeviceRegistry.register(ports[1].bus.busName(), ports[1].id, () -> inputs.turnConnected);
    CanDeviceRegistry.register(
        ports[2].bus.busName(), ports[2].id, () -> inputs.turnEncoderConnected);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry. Signals are sampled together, but a full queue can drop
    // a sample from one of them, so only use samples every signal has.
    int sampleCount =
        Math.min(
            inputs.odometryTimestamps.length,
            Math.min(inputs.odometryDrivePositionsRad.length, inputs.odometryTurnPositions.length));
    odometryPositions = new SwerveModulePosition[sampleCount];
    odometryTimestamps = new double[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters =
          inputs.odometryDrivePositionsRad[i] * DriveConstants.WHEEL_RADIUS.in(Meters);
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
      odometryTimestamps[i] = inputs.odometryTimestamps[i];
    }

    // Update alerts
    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
    turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
  }

  /** Runs the module with the specified setpoint state. Mutates the state to optimize it. */
  public void runSetpoint(SwerveModuleState state) {
    // Optimize velocity setpoint
    state.optimize(getAngle());
    // state.cosineScale(inputs.turnPosition);

    // Apply setpoints
    io.setDriveVelocity(state.speedMetersPerSecond / DriveConstants.WHEEL_RADIUS.in(Meters));
    io.setTurnPosition(state.angle);
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(new Rotation2d());
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  /** Makes both motors coast, or brake again. */
  public void setCoast(boolean coast) {
    io.setCoast(coast);
  }

  /** Returns whether the motors are connected. */
  public boolean isConnected() {
    return inputs.driveConnected && inputs.turnConnected;
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public double getPositionMeters() {
    return inputs.drivePositionRad * DriveConstants.WHEEL_RADIUS.in(Meters);
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * DriveConstants.WHEEL_RADIUS.in(Meters);
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return odometryTimestamps;
  }

  /** Returns the drive motor's supply (battery) current. */
  public double getDriveSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentAmps;
  }

  /** Changes the drive motor's supply current limit. */
  public void setDriveSupplyCurrentLimit(double amps) {
    io.setDriveSupplyCurrentLimit(amps);
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad;
  }

  /** Returns the module velocity in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    return Units.radiansToRotations(inputs.driveVelocityRadPerSec);
  }
}
