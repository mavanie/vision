// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import org.photonvision.PhotonCamera;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Field;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import first.robot.Constants.VisionConstants;
import first.robot.vision.OtherCamerasCalibration;
import first.robot.vision.TurntableCalibration;

/**
 * Sends the deployed field map to PhotonVision and calibrates where the cameras are on the robot.
 */
public class VisionSubsystem extends SubsystemBase {

  private final List<PhotonCamera> cameras =
      VisionConstants.CAMERAS.stream().map((c) -> new PhotonCamera(c.name())).toList();

  // PhotonVision saves any layout published here. This has to stay open so that PhotonVision still
  // gets the layout if it connects after the robot code starts.
  private final StringPublisher fieldLayoutPublisher =
      NetworkTableInstance.getDefault()
          .getStringTopic("/" + PhotonCamera.kTableName + "/field_layout")
          .publish();

  private Field field = new Field(); // has no tags until the field map is loaded

  private final TurntableCalibration calibration = new TurntableCalibration();
  private final OtherCamerasCalibration otherCamerasCalibration = new OtherCamerasCalibration();

  public VisionSubsystem() {
    publishFieldLayout();

    // Buttons on the dashboard, under /Tunables/Calibration.
    Tunables.publish("Calibration/Run", calibrateCamera());
    Tunables.publish("Calibration/RunOthers", calibrateOtherCameras());
  }

  /**
   * Finds where the first camera is on the robot, assuming its yaw is 0. Start it, spin the robot in
   * place in front of any tag in the field map, then stop it to get the result. Works while
   * disabled.
   */
  public Command calibrateCamera() {
    return startRun(
            () -> calibration.start(field),
            () -> cameras.get(0).getAllUnreadResults().forEach(calibration::addResult))
        .finallyDo(calibration::finish)
        .ignoringDisable(true)
        .withName("CalibrateCamera");
  }

  /**
   * Finds where the other cameras are on the robot from the first one. Park the robot where every
   * camera sees a tag in the field map, then start it. It stops by itself. Works while disabled.
   */
  public Command calibrateOtherCameras() {
    return startRun(
            () -> {
              // Throw away results from before the robot was parked.
              cameras.forEach(PhotonCamera::getAllUnreadResults);
              otherCamerasCalibration.start(field);
            },
            () -> {
              for (PhotonCamera camera : cameras) {
                for (var result : camera.getAllUnreadResults()) {
                  otherCamerasCalibration.addResult(camera.getName(), result);
                }
              }
            })
        .withTimeout(3)
        .finallyDo(otherCamerasCalibration::finish)
        .ignoringDisable(true)
        .withName("CalibrateOtherCameras");
  }

  private void publishFieldLayout() {
    Path file = Filesystem.getDeployDirectory()
      .toPath()
      .resolve("fields")
      .resolve(VisionConstants.FIELD_LAYOUT_FILE);
    try {
      Field loaded = Field.loadFromFile(file);
      if (loaded.getTags().isEmpty()) {
        throw new IllegalArgumentException("it has no field-tags");
      }
      fieldLayoutPublisher.set(Files.readString(file));
      field = loaded;
      Telemetry.log("Vision/activeField", field.getName());
    } catch (Exception e) {
      DriverStationErrors.reportError("Could not load field map " + file + ": " + e, false);
    }
  }
}
