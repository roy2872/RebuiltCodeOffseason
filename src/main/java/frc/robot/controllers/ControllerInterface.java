package frc.robot.controllers;

import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface ControllerInterface {

  public Trigger resetGyroButton();

  public double xVelocityAnalog();

  public double yVelocityAnalog();

  public double rotationVelocityAnalog();

  public Trigger alignToBumpButton();

  public Trigger intakeButton();

  public Trigger closeIntakeButton();

  /** Starts the intake homing routine. Override this for controllers that expose the control. */
  public default Trigger intakeForceHomeButton() {
    return new Trigger(() -> false);
  }

  public Trigger shootButton();

  public Trigger shootCloseButton();

  public Trigger purgeIntakeButton();

  public Trigger fetchButton();

  public Trigger fetchManualButton();

  public Trigger xLockOverride();

  /**
   * Vibrates the controller. Does nothing on controllers that can't.
   *
   * @param strength 0 (off) to 1
   */
  public default void setRumble(double strength) {}
}
