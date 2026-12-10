package frc.robot.canbus;

/**
 * Every CAN device on the robot: its CAN ID, which bus it is on, and what it is. The physical order
 * of the devices on each bus is in {@link CanTopology}.
 */
public enum Ports {
  // Swerve, read by TunerConstants
  FL_DRIVE(11, CanBusId.RIO, DeviceType.TALON_FX),
  FL_STEER(12, CanBusId.RIO, DeviceType.TALON_FX),
  FL_ENCODER(13, CanBusId.RIO, DeviceType.CANCODER),
  FR_DRIVE(21, CanBusId.RIO, DeviceType.TALON_FX),
  FR_STEER(22, CanBusId.RIO, DeviceType.TALON_FX),
  FR_ENCODER(23, CanBusId.RIO, DeviceType.CANCODER),
  BL_DRIVE(31, CanBusId.RIO, DeviceType.TALON_FX),
  BL_STEER(32, CanBusId.RIO, DeviceType.TALON_FX),
  BL_ENCODER(33, CanBusId.RIO, DeviceType.CANCODER),
  BR_DRIVE(41, CanBusId.RIO, DeviceType.TALON_FX),
  BR_STEER(42, CanBusId.RIO, DeviceType.TALON_FX),
  BR_ENCODER(43, CanBusId.RIO, DeviceType.CANCODER),

  INTAKE_ROLLERS_MAIN(51, CanBusId.RIO, DeviceType.SPARK_MAX),
  INTAKE_ROLLERS_FOLLOWER(52, CanBusId.RIO, DeviceType.SPARK_MAX),
  INTAKE_DEPLOY(53, CanBusId.RIO, DeviceType.SPARK_MAX),
  FEEDER_ROLLERS_MAIN(54, CanBusId.RIO, DeviceType.SPARK_MAX),
  FEEDER_ROLLERS_FOLLOWER1(55, CanBusId.RIO, DeviceType.SPARK_MAX),
  FEEDER_ROLLERS_FOLLOWER2(56, CanBusId.RIO, DeviceType.SPARK_MAX),
  SHOOTER_MAIN(57, CanBusId.RIO, DeviceType.SPARK_MAX),
  SHOOTER_FOLLOWER_1(58, CanBusId.RIO, DeviceType.SPARK_MAX),
  SHOOTER_FOLLOWER_2(59, CanBusId.RIO, DeviceType.SPARK_MAX),
  SHOOTER_FOLLOWER_3(60, CanBusId.RIO, DeviceType.SPARK_MAX),
  HOOD(62, CanBusId.RIO, DeviceType.SPARK_MAX),

  PDH(1, CanBusId.RIO, DeviceType.PDH);

  public enum DeviceType {
    TALON_FX,
    TALON_SRX,
    SPARK_MAX,
    CANCODER,
    PDH
  }

  public final int id;
  public final CanBusId bus;
  public final DeviceType type;

  private Ports(int id, CanBusId bus, DeviceType type) {
    this.id = id;
    this.bus = bus;
    this.type = type;
  }
}
