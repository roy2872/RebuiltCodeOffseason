package frc.robot.subsystems.vision.objectdetection;

import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.camera.CameraModel;
import frc.robot.subsystems.vision.camera.RobotCamera;

/**
 * Everything robot-specific about an object detection camera. See {@link VisionConstants.Cameras}.
 *
 * @param name camera name in PhotonVision
 * @param model camera optics, only used by the simulation
 * @param robotToCamera camera pose in the robot frame, WPILib convention (x forward, y left, z up,
 *     positive pitch looks down). Object positions are only as good as this is.
 * @param pipelineIndex PhotonVision pipeline to run
 * @param classId class of the wanted object in the model. Pipelines without classes ignore it
 * @param minConfidence detections less certain than this are ignored, 0 to 1
 * @param maxDistanceMeters objects farther than this from the camera are ignored. The distance
 *     comes from how far below the horizon the object is, so far away a small angle error is a big
 *     one
 */
public record ObjectDetectionConfig(
    String name,
    CameraModel model,
    Transform3d robotToCamera,
    int pipelineIndex,
    int classId,
    double minConfidence,
    double maxDistanceMeters)
    implements RobotCamera {}
