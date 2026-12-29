package first.robot.vision;

import java.util.ArrayList;
import java.util.List;

import org.ejml.simple.SimpleMatrix;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.telemetry.Telemetry;
import first.robot.Constants.VisionConstants;

/**
 * Finds where a camera is mounted relative to the robot's center of rotation by spinning the
 * robot (or a lazy susan) in place in front of a fixed AprilTag.
 *
 * <p>Call {@link #start}, then {@link #addResult} with each of the camera's results while the robot
 * spins, then {@link #finish}. Progress and the result are published under Calibration.
 *
 * <h2>Model</h2>
 *
 * Frames are NWU: x forward, y left, z up. Work in the tag frame, which does not move.
 *
 * <p>For each sample i the camera reports its pose in the tag frame: position p_i and rotation
 * R_i (camera axes expressed in tag axes). The robot spins about a fixed axis through point o with
 * direction n (both in the tag frame). The camera is rigid on the robot, so:
 *
 * <ul>
 *   <li>The robot's up axis expressed in camera axes, z_c, is constant: R_i z_c = n. This gives
 *       n and z_c together as the null vector of [R_i, -I] stacked over all samples.
 *   <li>The vector from the axis to the camera, expressed in camera axes, w, is constant: p_i = o +
 *       R_i w. Linear least squares in (o, w). Sliding o along the axis is a free direction, so we
 *       also require w to be perpendicular to the axis (w . z_c = 0), which puts o at camera height.
 * </ul>
 *
 * So the camera sits on a cylinder of radius |w| around the axis, and the tag sits on another
 * cylinder around the same axis. Everything is linear, so it is well-conditioned even when the tag
 * is only visible over a small arc of rotation, as long as there is some rotation.
 *
 * <p>The robot's forward (x) axis cannot be observed from spinning, so it is defined to be the
 * direction the camera points (camera yaw = 0). Heights cannot be observed either (only
 * differences), so the height of the tag center above the floor is an input.
 */
public final class FrontCameraCalibration {
  private final List<Pose3d> samples = new ArrayList<>();
  private Field field = new Field();
  private int tagId = -1; // set by the first tag seen
  private static final double CALIBRATION_MAX_AMBIGUITY = 0.2;
  private static final String CAMERA_NAME = VisionConstants.CAMERAS.get(0).name();

  /**
   * Start collecting samples, throwing away any from the last run.
   *
   * @param field the field layout, for the height of the tag
   */
  public void start(Field field) {
    this.field = field;
    samples.clear();
    tagId = -1;
  }

  /**
   * Collect a sample from a camera result.
   *
   * @param result a result from the camera being calibrated
   */
  public void addResult(PhotonPipelineResult result) {
    // Targets are sorted best first, so the first usable one is the best.
    for (PhotonTrackedTarget target : result.getTargets()) {
      int id = target.getFiducialId();
      // Ambiguity is -1 when the pose comes from MultiTag, which is fine to use.
      if (target.getPoseAmbiguity() > CALIBRATION_MAX_AMBIGUITY) {
        continue;
      }
      if (tagId == -1 && field.getTagPose(id).isPresent()) {
        // Every sample has to be of the same tag, so stay with this one.
        tagId = id;
      }
      if (id == tagId) {
        samples.add(Pose3d.ZERO.transformBy(target.getBestCameraToTarget().inverse()));
      }
    }
    Telemetry.log("Calibration/" + CAMERA_NAME + "/sampleCount", samples.size());
  }

  /** Fit the samples and report the result. */
  public void finish() {
    if (samples.size() < 3) {
      Telemetry.log(
          "Calibration/" + CAMERA_NAME + "/transform",
          "Failed: only " + samples.size() + " samples");
      return;
    }
    Transform3d robotToCamera = fit(samples, field.getTagPose(tagId).get().getZ());
    var t = robotToCamera.getTranslation();
    var r = robotToCamera.getRotation();
    Telemetry.log("Calibration/" + CAMERA_NAME + "/transform", String.format(
      "new Transform3d(new Translation3d(%.4f, %.4f, %.4f), new Rotation3d(%.5f, %.5f, %.5f))",
      t.getX(), t.getY(), t.getZ(), r.getX(), r.getY(), r.getZ())
    );
  }

  /**
   * Fit the camera mounting from samples.
   *
   * @param cameraInTag camera pose in tag space for each sample, at least 3 (the inverse of PhotonVision's
   *     bestCameraToTarget)
   * @param tagCenterHeightMeters height of the tag center above the floor
   * @return where the camera is on the robot, as PhotonPoseEstimator expects it (robot origin on the
   *     spin axis at floor level)
   */
  public static Transform3d fit(List<Pose3d> cameraInTag, double tagCenterHeightMeters) {
    int n = cameraInTag.size();
    SimpleMatrix[] rot = new SimpleMatrix[n];
    SimpleMatrix[] pos = new SimpleMatrix[n];
    for (int i = 0; i < n; i++) {
      rot[i] = cameraInTag.get(i).getRotation().toMatrix().getStorage();
      Translation3d t = cameraInTag.get(i).getTranslation();
      pos[i] = new SimpleMatrix(3, 1, true, t.getX(), t.getY(), t.getZ());
    }

    // 1. Spin axis: R_i z_c - n = 0 for all i. Null vector of A (3n x 6).
    SimpleMatrix a = new SimpleMatrix(3 * n, 6);
    for (int i = 0; i < n; i++) {
      a.insertIntoThis(3 * i, 0, rot[i]);
      a.insertIntoThis(3 * i, 3, SimpleMatrix.identity(3).negative());
    }
    // Singular values are sorted largest first, so the null vector is the last one. Compact, because
    // the full SVD builds a rows x rows matrix and there are thousands of rows.
    SimpleMatrix nullVec = a.svd(true).getV().extractVector(false, 5);
    SimpleMatrix zc = unit(nullVec.extractMatrix(0, 3, 0, 1));
    SimpleMatrix axis = unit(nullVec.extractMatrix(3, 6, 0, 1));
    if (axis.get(2) < 0) {
      // The null vector's sign is arbitrary; pick the axis pointing up in the tag frame (tag z is
      // up for an upright tag). z_c flips with it since R_i z_c = n.
      axis = axis.negative();
      zc = zc.negative();
    }

    // 2. Center and offset: [I R_i] [o; w] = p_i, plus w . z_c = 0.
    SimpleMatrix b = new SimpleMatrix(3 * n + 1, 6);
    SimpleMatrix y = new SimpleMatrix(3 * n + 1, 1);
    for (int i = 0; i < n; i++) {
      b.insertIntoThis(3 * i, 0, SimpleMatrix.identity(3));
      b.insertIntoThis(3 * i, 3, rot[i]);
      y.insertIntoThis(3 * i, 0, pos[i]);
    }
    b.insertIntoThis(3 * n, 3, zc.transpose());
    SimpleMatrix sol = b.solve(y); // least squares
    SimpleMatrix center = sol.extractMatrix(0, 3, 0, 1);
    SimpleMatrix w = sol.extractMatrix(3, 6, 0, 1);

    // 3. Robot axes in camera frame. x is the camera's forward axis made level, z up.
    SimpleMatrix xc = unit(perp(new SimpleMatrix(3, 1, true, 1, 0, 0), zc));
    SimpleMatrix yc = cross(zc, xc);
    SimpleMatrix robotAxesInCamera = new SimpleMatrix(3, 3);
    robotAxesInCamera.insertIntoThis(0, 0, xc);
    robotAxesInCamera.insertIntoThis(0, 1, yc);
    robotAxesInCamera.insertIntoThis(0, 2, zc);
    // Camera axes in robot frame is the transpose.
    SimpleMatrix cameraAxesInRobot = robotAxesInCamera.transpose();

    double cameraHeight = tagCenterHeightMeters + center.dot(axis);

    return new Transform3d(
        new Translation3d(w.dot(xc), w.dot(yc), cameraHeight),
        new Rotation3d(new org.wpilib.math.linalg.Matrix<>(cameraAxesInRobot)));
  }

  private static SimpleMatrix unit(SimpleMatrix v) {
    return v.divide(v.normF());
  }

  private static SimpleMatrix perp(SimpleMatrix v, SimpleMatrix axis) {
    return v.minus(axis.scale(v.dot(axis)));
  }

  private static SimpleMatrix cross(SimpleMatrix u, SimpleMatrix v) {
    return new SimpleMatrix(
        3,
        1,
        true,
        u.get(1) * v.get(2) - u.get(2) * v.get(1),
        u.get(2) * v.get(0) - u.get(0) * v.get(2),
        u.get(0) * v.get(1) - u.get(1) * v.get(0));
  }
}
