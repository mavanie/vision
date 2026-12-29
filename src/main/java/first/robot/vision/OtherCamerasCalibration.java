package first.robot.vision;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.telemetry.Telemetry;
import first.robot.Constants.VisionConstants;

/**
 * Finds where the other cameras are mounted from the first one, while the robot is parked.
 *
 * <p>The first camera's robotToCamera must already be in Constants. It gives the robot's pose on the
 * field, and each other camera's pose on the field is compared to that. The cameras can look at
 * different tags, as long as the tags are in the field map.
 */
public final class OtherCamerasCalibration {
  private static final double MAX_AMBIGUITY = 0.2;

  private final Map<String, List<Pose3d>> fieldToCamera = new HashMap<>();
  private Field field = new Field();

  /** Start collecting, throwing away any samples from the last run. */
  public void start(Field field) {
    this.field = field;
    fieldToCamera.clear();
    VisionConstants.CAMERAS.forEach(c -> fieldToCamera.put(c.name(), new ArrayList<>()));
  }

  /** Collect a camera's pose on the field, from the best tag that is in the field map. */
  public void addResult(String cameraName, PhotonPipelineResult result) {
    for (PhotonTrackedTarget target : result.getTargets()) {
      var tagPose = field.getTagPose(target.getFiducialId());
      // This works with or without MultiTag. With it, PhotonVision calculates each tag's transform
      // from the MultiTag pose and sets the ambiguity to -1.
      if (tagPose.isPresent() && target.getPoseAmbiguity() <= MAX_AMBIGUITY) {
        fieldToCamera
            .get(cameraName)
            .add(tagPose.get().transformBy(target.getBestCameraToTarget().inverse()));
        return;
      }
    }
  }

  /** Report robotToCamera for every camera but the first, under Calibration. */
  public void finish() {
    var first = VisionConstants.CAMERAS.get(0);
    for (var camera : VisionConstants.CAMERAS.subList(1, VisionConstants.CAMERAS.size())) {
      List<Pose3d> referencePoses = fieldToCamera.get(first.name());
      List<Pose3d> poses = fieldToCamera.get(camera.name());
      if (referencePoses.isEmpty() || poses.isEmpty()) {
        String missing = referencePoses.isEmpty() ? first.name() : camera.name();
        Telemetry.log("Calibration/" + camera.name(), "Failed: " + missing + " saw no usable tag");
        continue;
      }

      Pose3d fieldToRobot = average(referencePoses).transformBy(first.robotToCamera().inverse());
      Transform3d robotToCamera = new Transform3d(fieldToRobot, average(poses));
      var t = robotToCamera.getTranslation();
      var r = robotToCamera.getRotation();
      Telemetry.log(
          "Calibration/" + camera.name(),
          String.format(
              "new Transform3d(new Translation3d(%.4f, %.4f, %.4f), new Rotation3d(%.5f, %.5f, %.5f))",
              t.getX(), t.getY(), t.getZ(), r.getX(), r.getY(), r.getZ()));
    }
  }

  /** Average poses that are all close together. */
  private static Pose3d average(List<Pose3d> poses) {
    Translation3d translation = Translation3d.ZERO;
    Quaternion first = poses.get(0).getRotation().getQuaternion();
    Quaternion rotation = new Quaternion(0, 0, 0, 0);
    for (Pose3d pose : poses) {
      translation = translation.plus(pose.getTranslation());
      // q and -q are the same rotation, so give them all the same sign before adding.
      Quaternion q = pose.getRotation().getQuaternion();
      rotation = rotation.plus(q.dot(first) < 0 ? q.times(-1) : q);
    }
    return new Pose3d(translation.div(poses.size()), new Rotation3d(rotation.normalize()));
  }
}
