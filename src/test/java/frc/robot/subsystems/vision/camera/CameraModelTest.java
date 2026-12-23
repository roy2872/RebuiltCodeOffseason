package frc.robot.subsystems.vision.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class CameraModelTest {
  @Test
  void diagonalFovSurvivesTheRoundTrip() {
    CameraModel camera = CameraModel.fromDiagonalFov("test", 1280, 800, 90);
    assertEquals(90, camera.diagonalFovDeg(), 1e-9);
    // The lens sees more along the longer side, in the ratio of the resolution
    assertEquals(1.6, camera.tanHalfHorizontalFov() / camera.tanHalfVerticalFov(), 1e-9);
  }

  @Test
  void focalLengthOfHalfTheImageIsNinetyDegrees() {
    CameraModel camera = CameraModel.fromIntrinsics("test", 1000, 600, 500, 300);
    assertEquals(90, camera.horizontalFovDeg(), 1e-9);
    assertEquals(90, camera.verticalFovDeg(), 1e-9);
  }

  @Test
  void changingResolutionKeepsTheOptics() {
    CameraModel binned = CameraModel.LIMELIGHT_4.withResolution(640, 400);
    assertEquals(640, binned.widthPixels());
    assertEquals(400, binned.heightPixels());
    assertEquals(CameraModel.LIMELIGHT_4.horizontalFovDeg(), binned.horizontalFovDeg());
    assertEquals(CameraModel.LIMELIGHT_4.verticalFovDeg(), binned.verticalFovDeg());
  }
}
