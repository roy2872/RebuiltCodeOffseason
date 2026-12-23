package frc.robot.subsystems.vision.camera;

import edu.wpi.first.math.geometry.Transform3d;

/** What every camera on the robot has in common, whatever it is used for. */
public interface RobotCamera {
  /** Camera name on NetworkTables. */
  String name();

  CameraModel model();

  /**
   * Camera pose in the robot frame, WPILib convention (x forward, y left, z up, positive pitch
   * looks down).
   */
  Transform3d robotToCamera();
}
