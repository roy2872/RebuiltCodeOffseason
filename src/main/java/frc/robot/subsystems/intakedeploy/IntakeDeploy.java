package frc.robot.subsystems.intakedeploy;

import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.units.measure.Angle;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOSparkMax;
import frc.lib.util.power.PowerPriority;

public class IntakeDeploy extends ServoMotorSubsystem<SparkMaxConfig, MotorIOSparkMax> {

  public static final Setpoint<Angle> STOWED =
      Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.INTAKE_STOWED_ANGLE);
  public static final Setpoint<Angle> DEPLOYED =
      Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.INTAKE_DEPLOYED_ANGLE);
  public static final Setpoint<Angle> PARTIAL_IN =
      Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.INTAKE_PARTIAL_IN_ANGLE);

  public static final IntakeDeploy mInstance = new IntakeDeploy();

  private IntakeDeploy() {
    super(
        IntakeDeployConstants.getMotorIO(),
        "Intake Deploy",
        IntakeDeployConstants.INTAKE_ANGLE_TOLERANCE,
        IntakeDeployConstants.getServoHomingConfig());
    setCurrentPosition(IntakeDeployConstants.INTAKE_STOWED_ANGLE);
    enableStallProtection(IntakeDeployConstants.getStallProtectionConfig());
    // 1 motor x 20A smart limit
    enablePowerManagement(PowerPriority.MEDIUM, 10.0, 20.0);
  }
}
