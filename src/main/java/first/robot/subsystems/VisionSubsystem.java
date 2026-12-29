// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import java.util.HashMap;
import java.util.Map;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.networktables.MultiSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.system.Timer;

/** Finds every PhotonVision camera on NetworkTables and prints the AprilTags each one sees. */
public class VisionSubsystem extends SubsystemBase {
  private static final double PRINT_PERIOD_SECONDS = 1.0;

  private final NetworkTable photonTable =
      NetworkTableInstance.getDefault().getTable(PhotonCamera.kTableName);

  // Topics are only visible to us if something subscribes to them, so this has to stay alive for
  // camera discovery to work.
  private final MultiSubscriber topicSubscriber =
      new MultiSubscriber(
          NetworkTableInstance.getDefault(),
          new String[] {"/" + PhotonCamera.kTableName + "/"},
          PubSubOption.TOPICS_ONLY);

  private final Map<String, PhotonCamera> cameras = new HashMap<>();
  private final Map<String, PhotonPipelineResult> latestResults = new HashMap<>();
  private double lastPrintTime = Timer.getMonotonicTimestamp();

  @Override
  public void periodic() {
    // Read every loop so PhotonLib's queue doesn't overflow, but only print once per period.
    cameras.forEach(
        (name, camera) -> {
          for (var result : camera.getAllUnreadResults()) {
            latestResults.put(name, result);
          }
        });

    double now = Timer.getMonotonicTimestamp();
    if (now - lastPrintTime < PRINT_PERIOD_SECONDS) {
      return;
    }
    lastPrintTime = now;

    findNewCameras();
    if (cameras.isEmpty()) {
      System.out.println("[Vision] No PhotonVision cameras on NetworkTables yet");
    }
    for (String name : cameras.keySet()) {
      // Removing the result means a stalled camera is never reported using old data.
      printResult(name, latestResults.remove(name));
    }
  }

  private void findNewCameras() {
    for (String name : photonTable.getSubTables()) {
      if (!cameras.containsKey(name)
          && photonTable.getSubTable(name).getTopic("rawBytes").exists()) {
        System.out.println("[Vision] Found camera '" + name + "'");
        cameras.put(name, new PhotonCamera(name));
      }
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
