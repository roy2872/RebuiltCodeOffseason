package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class AllianceFlippingTest {
  private static final double LENGTH = Constants.FIELD_LENGTH.in(Units.Meters);
  private static final double WIDTH = Constants.FIELD_WIDTH.in(Units.Meters);
  private static final Pose2d POSE = new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(30));

  private AllianceStationID originalStation;

  @BeforeAll
  static void initialize() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void rememberAlliance() {
    originalStation = DriverStationSim.getAllianceStationId();
  }

  // The test classes share one simulated driver station, so leave it as it was found
  @AfterEach
  void restoreAlliance() {
    setAlliance(originalStation);
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
  }

  private static void assertPose(double x, double y, double degrees, Pose2d actual) {
    assertEquals(x, actual.getX(), 1e-9);
    assertEquals(y, actual.getY(), 1e-9);
    assertEquals(
        0.0, actual.getRotation().minus(Rotation2d.fromDegrees(degrees)).getDegrees(), 1e-9);
  }

  @Test
  void blueKeepsThePose() {
    setAlliance(AllianceStationID.Blue1);
    assertPose(2.0, 1.0, 30, AllianceFlipping.apply(POSE));
  }

  @Test
  void unknownAllianceKeepsThePose() {
    setAlliance(AllianceStationID.Unknown);
    assertPose(2.0, 1.0, 30, AllianceFlipping.apply(POSE));
  }

  @Test
  void redRotatesThePoseAroundTheFieldCenter() {
    setAlliance(AllianceStationID.Red1);
    assertPose(LENGTH - 2.0, WIDTH - 1.0, 210, AllianceFlipping.apply(POSE));
  }

  @Test
  void flippingTwiceReturnsToTheStart() {
    setAlliance(AllianceStationID.Red1);
    assertPose(2.0, 1.0, 30, AllianceFlipping.apply(AllianceFlipping.apply(POSE)));
  }

  @Test
  void mirrorsRightToLeftOnTheSameSideOfTheField() {
    assertPose(2.0, WIDTH - 1.0, -30, AllianceFlipping.mirrorPoseRightLeft(POSE));
  }
}
