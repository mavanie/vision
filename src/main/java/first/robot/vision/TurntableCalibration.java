package first.robot.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.OptionalInt;

import org.ejml.simple.SimpleMatrix;
import org.ejml.simple.SimpleSVD;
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
 * <p>Call {@link #start}, then {@link #addResult} with every camera result while the robot spins, then
 * {@link #finish}. Progress and the result are published under Calibration.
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
public final class TurntableCalibration {
  private final String cameraName;
  private final List<Pose3d> samples = new ArrayList<>();
  private Field field = new Field();
  private OptionalInt tagId = OptionalInt.empty(); // set by the first tag seen
  private boolean running = false;

  /**
   * Creates a calibration for one camera.
   *
   * @param cameraName the camera's name in PhotonVision
   */
  public TurntableCalibration(String cameraName) {
    this.cameraName = cameraName;
  }

  /**
   * Start collecting samples, throwing away any from the last run.
   *
   * @param field the field map, for the height of the tag
   */
  public void start(Field field) {
    this.field = field;
    samples.clear();
    tagId = OptionalInt.empty();
    running = true;
    report("Waiting for " + cameraName + " to see a tag in the field map");
  }

  /**
   * Collect a sample from a camera result. Call this with every result. It does nothing unless a
   * calibration is running and the result is from the camera being calibrated.
   */
  public void addResult(String resultCameraName, PhotonPipelineResult result) {
    if (!running || !resultCameraName.equals(cameraName)) {
      return;
    }

    // Targets are sorted best first, so the first usable one is the best.
    for (PhotonTrackedTarget target : result.getTargets()) {
      int id = target.getFiducialId();
      Transform3d cameraToTag = target.getBestCameraToTarget();
      // Ambiguity is -1 when the pose comes from MultiTag, which is fine to use. The transform is all
      // zeros when there is no pose.
      boolean usable =
          target.getPoseAmbiguity() <= VisionConstants.CALIBRATION_MAX_AMBIGUITY
              && cameraToTag.getTranslation().getNorm() > 0;
      if (usable && tagId.isEmpty() && field.getTagPose(id).isPresent()) {
        // Every sample has to be of the same tag, so stay with this one.
        tagId = OptionalInt.of(id);
        report("Collecting from " + cameraName + " with tag " + id);
      }
      if (usable && tagId.equals(OptionalInt.of(id))) {
        samples.add(Pose3d.ZERO.transformBy(cameraToTag.inverse()));
      }
    }
    Telemetry.log("Calibration/sampleCount", samples.size());
  }

  /** Stop collecting, fit the samples and report the result. */
  public void finish() {
    running = false;
    if (tagId.isEmpty()) {
      report(
          "Failed: " + cameraName + " never saw a usable tag that is in the field map");
      return;
    }
    int id = tagId.getAsInt();
    try {
      double tagHeight = field.getTagPose(id).orElseThrow().getZ();
      var result = fit(samples, tagHeight);
      Telemetry.log("Calibration/robotToCamera", result.robotToCamera(), Transform3d.struct);
      String warning =
          result.arcDegrees() < VisionConstants.CALIBRATION_MIN_ARC_DEGREES
              ? "\n  WARNING: not enough rotation, don't trust this result"
              : "";
      String fit =
          String.format("%s with tag %d (%.3f m high)%n%s%s", cameraName, id, tagHeight, result, warning);
      System.out.println("[Calibration] " + fit);
      Telemetry.log("Calibration/fit", fit);
      report(result.toJava());
    } catch (RuntimeException e) {
      report("Failed: " + e.getMessage());
    }
  }

  private static void report(String status) {
    System.out.println("[Calibration] " + status);
    Telemetry.log("Calibration/status", status);
  }

  /**
   * Result of a fit.
   *
   * @param robotToCamera where the camera is on the robot, as PhotonPoseEstimator expects it (robot
   *     origin on the spin axis at floor level)
   * @param cameraRadiusMeters distance from spin axis to camera
   * @param tagRadiusMeters horizontal distance from spin axis to tag center
   * @param positionRmsMeters RMS of p_i - (o + R_i w), how well the camera moved on a circle
   * @param axisRmsDegrees RMS angle between R_i z_c and n, how consistent the spin axis was
   * @param arcDegrees total rotation covered by the samples (bigger is better, aim for 45+)
   * @param samples number of samples used
   */
  public record Result(
      Transform3d robotToCamera,
      double cameraRadiusMeters,
      double tagRadiusMeters,
      double positionRmsMeters,
      double axisRmsDegrees,
      double arcDegrees,
      int samples) {
    /** The robotToCamera transform as Java code, in meters and radians, to paste into Constants. */
    public String toJava() {
      var t = robotToCamera.getTranslation();
      var r = robotToCamera.getRotation();
      // Locale.ROOT so that decimals are never written with a comma.
      return String.format(
          Locale.ROOT,
          "new Transform3d(new Translation3d(%.4f, %.4f, %.4f), new Rotation3d(%.5f, %.5f, %.5f));",
          t.getX(), t.getY(), t.getZ(), r.getX(), r.getY(), r.getZ());
    }

    /** How good the fit was, and the angles in degrees. */
    @Override
    public String toString() {
      var r = robotToCamera.getRotation();
      return String.format(
          "  camera roll=%.2f pitch=%.2f yaw=%.2f deg%n"
              + "  camera radius=%.4f m, tag radius=%.4f m%n"
              + "  fit: position RMS=%.2f mm, axis RMS=%.3f deg, arc=%.1f deg, samples=%d",
          Math.toDegrees(r.getX()), Math.toDegrees(r.getY()), Math.toDegrees(r.getZ()),
          cameraRadiusMeters, tagRadiusMeters,
          positionRmsMeters * 1000, axisRmsDegrees, arcDegrees, samples);
    }
  }

  /**
   * Fit the camera mounting from samples.
   *
   * @param cameraInTag camera pose in tag space for each sample (the inverse of PhotonVision's
   *     bestCameraToTarget)
   * @param tagCenterHeightMeters height of the tag center above the floor
   * @return the fit
   */
  public static Result fit(List<Pose3d> cameraInTag, double tagCenterHeightMeters) {
    int n = cameraInTag.size();
    if (n < 3) {
      throw new IllegalArgumentException("Need at least 3 samples, got " + n);
    }

    SimpleMatrix[] rot = new SimpleMatrix[n];
    SimpleMatrix[] pos = new SimpleMatrix[n];
    for (int i = 0; i < n; i++) {
      rot[i] = cameraInTag.get(i).getRotation().toMatrix().getStorage();
      pos[i] = vec(cameraInTag.get(i).getTranslation());
    }

    // 1. Spin axis: R_i z_c - n = 0 for all i. Null vector of A (3n x 6).
    SimpleMatrix a = new SimpleMatrix(3 * n, 6);
    for (int i = 0; i < n; i++) {
      a.insertIntoThis(3 * i, 0, rot[i]);
      a.insertIntoThis(3 * i, 3, SimpleMatrix.identity(3).negative());
    }
    SimpleMatrix nullVec = smallestRightSingularVector(a);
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
    double constraintWeight = Math.sqrt(n);
    b.insertIntoThis(3 * n, 3, transpose(zc).scale(constraintWeight));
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
    SimpleMatrix cameraAxesInRobot = transpose(robotAxesInCamera);

    double cameraRadius = w.normF();
    double cameraHeight = tagCenterHeightMeters + center.dot(axis);
    SimpleMatrix tagFromCenter = center.negative();
    double tagRadius = tagFromCenter.minus(axis.scale(tagFromCenter.dot(axis))).normF();

    // 4. Residuals and coverage.
    double posSq = 0;
    double axisSq = 0;
    SimpleMatrix ref1 = unit(perp(rot[0].mult(xc), axis));
    SimpleMatrix ref2 = cross(axis, ref1);
    double minAngle = 0;
    double maxAngle = 0;
    double prev = 0;
    double unwrapped = 0;
    for (int i = 0; i < n; i++) {
      SimpleMatrix e = pos[i].minus(center).minus(rot[i].mult(w));
      posSq += e.dot(e);
      double cos = Math.max(-1, Math.min(1, rot[i].mult(zc).dot(axis)));
      double ang = Math.acos(cos);
      axisSq += ang * ang;

      SimpleMatrix heading = rot[i].mult(xc);
      double theta = Math.atan2(heading.dot(ref2), heading.dot(ref1));
      if (i > 0) {
        double d = Math.IEEEremainder(theta - prev, 2 * Math.PI);
        unwrapped += d;
      }
      prev = theta;
      minAngle = Math.min(minAngle, unwrapped);
      maxAngle = Math.max(maxAngle, unwrapped);
    }

    Transform3d robotToCamera =
        new Transform3d(
            new Translation3d(w.dot(xc), w.dot(yc), cameraHeight),
            new Rotation3d(new org.wpilib.math.linalg.Matrix<>(cameraAxesInRobot)));

    return new Result(
        robotToCamera,
        cameraRadius,
        tagRadius,
        Math.sqrt(posSq / n),
        Math.toDegrees(Math.sqrt(axisSq / n)),
        Math.toDegrees(maxAngle - minAngle),
        n);
  }

  private static SimpleMatrix vec(Translation3d t) {
    return new SimpleMatrix(3, 1, true, t.getX(), t.getY(), t.getZ());
  }

  private static SimpleMatrix transpose(SimpleMatrix m) {
    return m.transpose();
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

  private static SimpleMatrix smallestRightSingularVector(SimpleMatrix m) {
    // Compact, because the full SVD builds a rows x rows matrix and there are thousands of rows.
    SimpleSVD<SimpleMatrix> svd = m.svd(true);
    SimpleMatrix s = svd.getW();
    int cols = m.getNumCols();
    int best = 0;
    for (int i = 1; i < cols; i++) {
      if (s.get(i, i) < s.get(best, best)) {
        best = i;
      }
    }
    return svd.getV().extractVector(false, best);
  }
}
