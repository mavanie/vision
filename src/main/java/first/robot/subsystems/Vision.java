// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;

import com.ctre.phoenix6.Utils;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import first.robot.Constants.VisionConstants;
import first.robot.vision.FrontCameraCalibration;
import first.robot.vision.SideCameraCalibration;

/**
 * Sends the deployed field layout to PhotonVision, corrects the swerve pose from the tags the cameras
 * see, and calibrates where the cameras are on the robot.
 */
public class Vision extends SubsystemBase {
  private static class VisionCamera {
    final PhotonCamera camera;
    final PhotonPoseEstimator estimator;
    List<Integer> visibleTagIds = List.of();
    double lastFrameTime = Double.NEGATIVE_INFINITY;

    VisionCamera(PhotonCamera camera, PhotonPoseEstimator estimator) {
      this.camera = camera;
      this.estimator = estimator;
    }
  }

  private final Swerve swerve;
  private final List<VisionCamera> cameras;

  // PhotonVision saves any layout published here. This has to stay open so that PhotonVision still
  // gets the layout if it connects after the robot code starts.
  private final StringPublisher fieldLayoutPublisher =
      NetworkTableInstance.getDefault()
          .getStringTopic("/" + PhotonCamera.kTableName + "/field_layout")
          .publish();

  private Field field = new Field(); // has no tags until the field layout is loaded

  private final FrontCameraCalibration frontCameraCalibration = new FrontCameraCalibration();
  private final SideCameraCalibration sideCameraCalibration = new SideCameraCalibration();

  public Vision(Swerve swerve) {
    this.swerve = swerve;
    publishFieldLayout();

    cameras = VisionConstants.CAMERAS.stream().map(c ->
      new VisionCamera(new PhotonCamera(c.name()), new PhotonPoseEstimator(field, c.robotToCamera()))
    ).toList();

    // As the default command, this pauses during a calibration, which needs the same results.
    setDefaultCommand(run(this::updateVision).ignoringDisable(true).withName("UpdateVision"));

    Tunables.publish("Calibration/CalibrateFrontCamera", calibrateFrontCamera());
    Tunables.publish("Calibration/CalibrateSideCameras", calibrateSideCameras());
  }

  /** Logs where every tag seen right now is on the field, to draw as AdvantageScope vision targets. */
  private void publishVisibleTags() {
    double now = Timer.getMonotonicTimestamp();
    Set<Integer> ids = new TreeSet<>();
    for (var cam : cameras) {
      // Cameras are slower than the robot loop, so keep their tags until they stop sending frames.
      if (now - cam.lastFrameTime < 0.25) {
        ids.addAll(cam.visibleTagIds);
      }
    }
    Telemetry.log(
        "Vision/visibleTags",
        ids.stream().map(field::getTagPose).flatMap(Optional::stream).toArray(Pose3d[]::new));
  }

  /** Gives every new camera result to the swerve pose estimator. */
  private void updateVision() {
    Rotation2d heading = swerve.getState().Pose.getRotation();

    for (var cam : cameras) {
      cam.estimator.addHeadingData(Timer.getMonotonicTimestamp(), heading);

      for (var result : cam.camera.getAllUnreadResults()) {
        cam.visibleTagIds = result.getTargets().stream().map(t -> t.getFiducialId()).toList();
        cam.lastFrameTime = Timer.getMonotonicTimestamp();

        cam.estimator.estimateCoprocMultiTagPose(result)
            .or(() -> cam.estimator.estimatePnpDistanceTrigSolvePose(result))
            .ifPresent(est -> {
                  Telemetry.log("Vision/" + cam.camera.getName(), est.estimatedPose);
                  swerve.addVisionMeasurement(
                      est.estimatedPose.toPose2d(),
                      toPhoenixTime(est.timestampSeconds),
                      stdDevsFor(est));
                });
      }
    }
    publishVisibleTags();
  }

  /**
   * PhotonVision timestamps use WPILib's monotonic clock, but Phoenix's addVisionMeasurement wants
   * the Phoenix clock.
   */
  private static double toPhoenixTime(double photonSeconds) {
    return photonSeconds - Timer.getMonotonicTimestamp() + Utils.getCurrentTimeSeconds();
  }

  /** How wrong a pose might be (x meters, y meters, heading radians). Bigger means trust it less. */
  private static Matrix<N3, N1> stdDevsFor(EstimatedRobotPose est) {
    int tagCount = est.targetsUsed.size();
    double avgDist =
        est.targetsUsed.stream()
            .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
            .average()
            .orElse(99);

    double xy = (tagCount >= 2 ? 0.3 : 0.9) * (1 + avgDist * avgDist / 30);
    // Single-tag heading IS the robot heading, so it adds nothing. Only MultiTag nudges heading.
    double theta = tagCount >= 2 ? 0.5 * (1 + avgDist * avgDist / 30) : 9999;
    return VecBuilder.fill(xy, xy, theta);
  }

  /**
   * Finds where the front camera is on the robot, assuming its yaw is 0. Start it, spin the robot in
   * place in front of any tag in the field layout, then stop it to get the result. Works while
   * disabled.
   */
  public Command calibrateFrontCamera() {
    return startRun(
            () -> frontCameraCalibration.start(field),
            () -> cameras.get(0).camera.getAllUnreadResults().forEach(frontCameraCalibration::addResult))
        .finallyDo(frontCameraCalibration::finish)
        .ignoringDisable(true)
        .withName("CalibrateFrontCamera");
  }

  /**
   * Finds where the side cameras are on the robot from the front one. Park the robot where every
   * camera sees a tag in the field layout, then start it. It stops by itself. Works while disabled.
   */
  public Command calibrateSideCameras() {
    return startRun(
            () -> {
              // Throw away results from before the robot was parked.
              cameras.forEach(cam -> cam.camera.getAllUnreadResults());
              sideCameraCalibration.start(field);
            },
            () -> {
              for (var cam : cameras) {
                for (var result : cam.camera.getAllUnreadResults()) {
                  sideCameraCalibration.addResult(cam.camera.getName(), result);
                }
              }
            })
        .withTimeout(3)
        .finallyDo(sideCameraCalibration::finish)
        .ignoringDisable(true)
        .withName("CalibrateSideCameras");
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
      Telemetry.log("Vision/fieldLayoutName", field.getName());
    } catch (Exception e) {
      DriverStationErrors.reportError("Could not load field layout " + file + ": " + e, false);
    }
  }
}
