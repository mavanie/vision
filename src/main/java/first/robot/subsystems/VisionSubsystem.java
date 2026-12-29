// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Field;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import first.robot.Constants.VisionConstants;

/**
 * Sends the deployed field map to PhotonVision and prints the AprilTags seen by each camera.
 */
public class VisionSubsystem extends SubsystemBase {
  private static final double PRINT_PERIOD_SECONDS = 1.0;

  private final List<PhotonCamera> cameras =
      VisionConstants.CAMERA_NAMES.stream().map(PhotonCamera::new).toList();
  private final Map<String, PhotonPipelineResult> latestResults = new HashMap<>();
  private double lastPrintTime = Timer.getMonotonicTimestamp();

  // PhotonVision saves any layout published here. This has to stay open so that PhotonVision still
  // gets the layout if it connects after the robot code starts.
  private final StringPublisher fieldLayoutPublisher =
      NetworkTableInstance.getDefault()
          .getStringTopic("/" + PhotonCamera.kTableName + "/field_layout")
          .publish();

  public VisionSubsystem() {
    publishFieldLayout();
  }

  private void publishFieldLayout() {
    Path file =
        Filesystem.getDeployDirectory()
            .toPath()
            .resolve("fields")
            .resolve(VisionConstants.FIELD_LAYOUT_FILE);
    try {
      // Parse it first so that a broken file is reported here and never sent to PhotonVision.
      Field field = Field.loadFromFile(file);
      if (field.getTags().isEmpty()) {
        throw new IllegalArgumentException("it has no field-tags");
      }
      fieldLayoutPublisher.set(Files.readString(file));
      Telemetry.log("Vision/activeField", field.getName());
    } catch (Exception e) {
      DriverStationErrors.reportError("Could not load field map " + file + ": " + e, false);
    }
  }

  @Override
  public void periodic() {
    // Read every loop so PhotonLib's queue doesn't overflow, but only print once per period.
    for (PhotonCamera camera : cameras) {
      for (var result : camera.getAllUnreadResults()) {
        latestResults.put(camera.getName(), result);
      }
    }

    double now = Timer.getMonotonicTimestamp();
    if (now - lastPrintTime < PRINT_PERIOD_SECONDS) {
      return;
    }
    lastPrintTime = now;

    for (PhotonCamera camera : cameras) {
      // Removing the result means a stalled camera is never reported using old data.
      printResult(camera.getName(), latestResults.remove(camera.getName()));
    }
  }

  private static void printResult(String cameraName, PhotonPipelineResult result) {
    if (result == null) {
      System.out.printf("[Vision] %s: no new frames%n", cameraName);
      return;
    }

    System.out.printf("[Vision] %s: %d target(s)%n", cameraName, result.getTargets().size());
    for (PhotonTrackedTarget target : result.getTargets()) {
      System.out.printf(
          "[Vision]   tag %d: yaw=%.1f deg, pitch=%.1f deg, area=%.2f%%",
          target.getFiducialId(), target.getYaw(), target.getPitch(), target.getArea());

      // The transform is all zeros unless the camera is calibrated and the pipeline is in 3D mode.
      var translation = target.getBestCameraToTarget().getTranslation();
      if (translation.getNorm() > 0) {
        System.out.printf(
            ", distance=%.2f m (x=%.2f, y=%.2f, z=%.2f), ambiguity=%.2f%n",
            translation.getNorm(),
            translation.getX(),
            translation.getY(),
            translation.getZ(),
            target.getPoseAmbiguity());
      } else {
        System.out.println(", no 3D pose");
      }
    }
  }
}
