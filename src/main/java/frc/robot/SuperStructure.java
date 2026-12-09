// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.MotorIO.Mode;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.Constants.ForceHomeConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodConstants;
import frc.robot.subsystems.intakedeploy.IntakeDeploy;
import frc.robot.subsystems.intakedeploy.IntakeDeployConstants;
import frc.robot.subsystems.intakerollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;

public class SuperStructure extends SubsystemBase {

  public static final SuperStructure mInstance = new SuperStructure();

  private final Debouncer intakeForceHomeDebouncer =
      new Debouncer(ForceHomeConstants.INTAKE_FORCE_DEBOUNCE.in(Seconds));

  private final Debouncer hoodForceHomeDebouncer =
      new Debouncer(ForceHomeConstants.HOOD_FORCE_DEBOUNCE.in(Seconds));

  @Override
  public void periodic() {}

  public Command intakeForceHomeCommand() {
    return Commands.parallel(
            IntakeDeploy.mInstance
                .startRun(
                    () -> {
                      // Drive toward the stow hard stop for a bounded time.
                      IntakeDeploy.mInstance.applySetpoint(
                          Setpoint.withVoltageSetpoint(Volts.of(-9.0)));
                      // After the setpoint, which re-enables them if it ends homing. The zero may
                      // be
                      // wrong, so the reverse soft limit must not stop it short of the stop.
                      IntakeDeploy.mInstance.useSoftLimits(false);
                    },
                    () -> {})
                // Always neutral the motor first, including when canceled.
                .finallyDo(
                    () -> IntakeDeploy.mInstance.applySetpoint(Setpoint.withNeutralSetpoint())),
            // Spin the rollers backwards at intake speed while homing.
            IntakeRollers.mInstance.runEnd(
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.HOMING_REVERSE),
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.IDLE)))
        // runEnd() does not finish by itself; make this command end after one second.
        .withTimeout(1.0)
        // finallyDo runs both after the timeout and after scheduler cancellation.
        .finallyDo(
            () -> {
              IntakeDeploy.mInstance.setCurrentPosition(IntakeDeployConstants.INTAKE_STOWED_ANGLE);
              IntakeDeploy.mInstance.useSoftLimits(true);
            })
        .ignoringDisable(true)
        .withName("Force Intake Home and Zero");
  }

  public Command hoodForceHomeCommand() {
    return Commands.sequence(
            Commands.deadline(
                Commands.waitUntil(
                    () ->
                        hoodForceHomeDebouncer.calculate(
                            Hood.mInstance.getVelocity().abs(DegreesPerSecond)
                                    <= ForceHomeConstants.HOOD_MIN_HOME_VELOCITY.in(
                                        DegreesPerSecond)
                                && Hood.mInstance.getSetpoint().mode == Mode.VOLTAGE)),
                Hood.mInstance.setpointCommand(
                    Setpoint.withVoltageSetpoint(Volts.of(5.0).unaryMinus()))),
            Hood.mInstance.setpointCommand(Setpoint.withNeutralSetpoint()),
            Hood.mInstance.runOnce(
                () -> Hood.mInstance.setCurrentPosition(HoodConstants.HOOD_MIN_ANGLE)))
        .ignoringDisable(true)
        .withName("Force Hood Home");
  }

  public Command stopCommand() {
    return Commands.parallel(
        Feeder.mInstance.setpointCommand(Feeder.IDLE),
        Hood.mInstance.setpointCommand(Hood.STOWED),
        IntakeDeploy.mInstance.setpointCommand(IntakeDeploy.PARTIAL_IN),
        IntakeRollers.mInstance.setpointCommand(IntakeRollers.IDLE),
        Shooter.mInstance.setpointCommand(Shooter.IDLE));
  }

  public Command stopCloseIntakeCommand() {
    return Commands.parallel(
            IntakeDeploy.mInstance.setpointCommand(IntakeDeploy.PARTIAL_IN),
            IntakeRollers.mInstance.runEnd(
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.INTAKE_WHILE_CLOSING),
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.IDLE)))
        .withName("Close Intake");
  }

  public Command intakeExhaustCommand() {
    return Commands.parallel(
        IntakeDeploy.mInstance.setpointCommandWithWait(IntakeDeploy.DEPLOYED),
        Commands.parallel(
            IntakeRollers.mInstance.runEnd(
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.OUTTAKE),
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.IDLE)),
            Feeder.mInstance.runEnd(
                () -> Feeder.mInstance.applySetpoint(Feeder.SLOW_REVERSE),
                () -> Feeder.mInstance.applySetpoint(Feeder.IDLE))));
  }

  public Command intakeCommand() {
    return Commands.parallel(
            IntakeDeploy.mInstance.setpointCommandWithWait(IntakeDeploy.DEPLOYED),
            IntakeRollers.mInstance.runEnd(
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.INTAKE),
                () -> IntakeRollers.mInstance.applySetpoint(IntakeRollers.IDLE)))
        .withName("Intake");
  }

  public Command idleIntakeRollers() {
    return IntakeRollers.mInstance.setpointCommand(IntakeRollers.IDLE).withName("Idle Intake");
  }

  public Command shoot() {
    return shoot(true);
  }

  /**
   * @param autoAlign turn the robot toward the target and wait for the heading before feeding. When
   *     false the command doesn't require the drive, so the driver keeps driving and aims by hand.
   */
  public Command shoot(boolean autoAlign) {
    Command aim =
        autoAlign
            ? DriveCommands.autoAlignAngle(
                Drive.mInstance,
                () -> Rotation2d.fromDegrees(RobotState.mInstance.getShootInfo().get(2)))
            : Commands.none();
    return Commands.parallel(
            Commands.runOnce(
                () -> {
                  Feeder.mInstance.applySetpoint(Feeder.IDLE);
                }),
            Shooter.mInstance.followSetpointCommand(
                () ->
                    Setpoint.withMotionMagicVelocitySetpoint(
                        Units.RotationsPerSecond.of(RobotState.mInstance.getShootInfo().get(1)))),
            Hood.mInstance.followSetpointCommand(
                () ->
                    Setpoint.withMotionMagicSetpoint(
                        Units.Degrees.of(RobotState.mInstance.getShootInfo().get(0)))),
            aim,
            Commands.sequence(
                Commands.waitUntil(
                    () -> {
                      boolean driveReady =
                          !autoAlign
                              || RobotState.mInstance.atAngle(
                                  Rotation2d.fromDegrees(
                                      RobotState.mInstance.getShootInfo().get(2)),
                                  Degrees.of(1));

                      boolean spunUp =
                          !RobotState.mInstance.isShootingAtHub()
                              ? shooterAndHoodSpunUp(Units.RPM.of(150))
                              : shooterAndHoodSpunUp();
                      return driveReady && spunUp && hubReady();
                    }),
                Commands.parallel(
                    Feeder.mInstance.followSetpointCommand(Feeder.mInstance::getFeedVoltageSetpoint)
                    // Drive x pose

                    )))
        // Scheduler interruption must not leave continuous-output mechanisms running.
        .finallyDo(
            () -> {
              Feeder.mInstance.applySetpoint(Feeder.IDLE);
              // Shooter.mInstance.applySetpoint(Shooter.IDLE);
            })
        // .finallyDo(() ->
        // Cameras.mInstance.setSTDDeviations(CamerasConstants.DEFAULT_STD_DEVIATION))
        .withName("Shoot");
  }

  /**
   * Spins the shooter and moves the hood for the current shot without feeding or turning the robot,
   * so it can run while driving to a shooting spot.
   */
  public Command spinUpCommand() {
    return Commands.parallel(
            Shooter.mInstance.followSetpointCommand(
                () ->
                    Setpoint.withVelocitySetpoint(
                        Units.RotationsPerSecond.of(RobotState.mInstance.getShootInfo().get(1)))),
            Hood.mInstance.followSetpointCommand(
                () ->
                    Setpoint.withMotionMagicSetpoint(
                        Units.Degrees.of(RobotState.mInstance.getShootInfo().get(0)))))
        .withName("Spin Up");
  }

  /** Ferrying is always allowed; hub shots wait for our hub (or the Hub Always Active override). */
  private static boolean hubReady() {
    return !RobotState.mInstance.isShootingAtHub() || HubShiftTracker.mInstance.canScore();
  }

  public Command stopShooting() {
    return Commands.sequence(
            Commands.parallel(
                Feeder.mInstance.setpointCommand(Feeder.IDLE),
                Hood.mInstance.setpointCommand(Hood.STOWED),
                Shooter.mInstance.setpointCommand(Shooter.FERRY)),
            Commands.waitSeconds(1.0),
            Shooter.mInstance.setpointCommand(Shooter.IDLE))
        // This runs for both normal completion and scheduler cancellation during ferrying.
        .finallyDo(() -> Shooter.mInstance.applySetpoint(Shooter.IDLE))
        .withName("Stop Shooting");
  }

  public boolean shooterAndHoodSpunUp() {
    boolean shooterReady = Shooter.mInstance.spunUpDebounced();
    boolean hoodReady = Hood.mInstance.nearPositionSetpoint();
    SmartDashboard.putBoolean("Shooter Spun Up", shooterReady);
    SmartDashboard.putBoolean("Hood In Position", hoodReady);
    return shooterReady && hoodReady;
  }

  public boolean shooterAndHoodSpunUp(AngularVelocity epsilon) {
    boolean shooterReady = Shooter.mInstance.spunUpDebounced(epsilon);
    boolean hoodReady = Hood.mInstance.nearPositionSetpoint();
    SmartDashboard.putBoolean("Shooter Spun Up", shooterReady);
    SmartDashboard.putBoolean("Hood In Position", hoodReady);
    return shooterReady && hoodReady;
  }
}
