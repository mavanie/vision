 # Multi-Camera Vision Pose Estimation

How the robot uses three cameras to know where it is on the field, in auton and teleop.

## The big idea

Odometry (wheel encoders + gyro) tells us where the robot is, but it drifts: wheels slip,
robots get bumped. AprilTags on the field let us *correct* that drift.

We do **not** try to combine the three cameras ourselves. Each camera independently says
"I think the robot is here, at this time" and hands that guess to the drivetrain's pose
estimator (built into CTRE's Phoenix 6 `SwerveDrivetrain`, which our `Swerve` subsystem
extends). The pose estimator is a Kalman filter: it is built to blend many noisy measurements,
arriving at different times, with how much it trusts each one. That is exactly the
"fusion" job, and it is already written and tested.

```
 Camera A ─┐                                         ┌───────────────────────────┐
 Camera B ─┼─► PhotonVision (Mac Mini) ── NT ──►     │ SystemCore robot code     │
 Camera C ─┘   one MultiTag pipeline per camera      │                           │
                                                     │ PhotonCamera A ─► estimate├─┐
                                                     │ PhotonCamera B ─► estimate├─┼─► addVisionMeasurement()
                                                     │ PhotonCamera C ─► estimate├─┘          │
                                                     │                           │            ▼
              wheels + gyro (Phoenix odometry thread) ──────────────────────────► Swerve pose estimator
                                                     └───────────────────────────┘            │
                                                                                              ▼
                                                                                  robot pose (auton paths,
                                                                                  auto-aim, dashboard)
```

## What each piece does

### 1. PhotonVision on the Mac Mini

- One [AprilTag pipeline](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/about-apriltags.html)
  per camera, with [3D mode](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/3D-tracking.html)
  on and [MultiTag](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html)
  enabled (Output tab → "Do Multi-Target Estimation").
- Leave "Always Do Single-Target Estimation" **off**. PhotonVision still solves any tag
  that MultiTag didn't use (so a lone tag always gets its own solve). It only skips tags
  already covered by a MultiTag result.
- When a camera sees 2+ tags, PhotonVision solves one pose using *all* the tag corners in
  that image (much more accurate than one tag). This is the "MultiTag" result.
- When it sees only 1 tag, we fall back to a single-tag pose (see
  [section 4](#4-robot-code-photonlib)).
- PhotonVision publishes results to the **SystemCore's NetworkTables server**. Set the
  team number / NT server address in PhotonVision's
  [network settings](https://docs.photonvision.org/en/latest/docs/quick-start/networking.html)
  to point at the SystemCore.
- PhotonVision timestamps every frame and
  [syncs its clock with the robot](https://docs.photonvision.org/en/latest/docs/contributing/design-descriptions/time-sync.html),
  so the robot knows *when* each picture was taken, not just when it arrived.

**Each camera must have a [lens (intrinsic) calibration](https://docs.photonvision.org/en/latest/docs/calibration/calibration.html)**
done in PhotonVision at the exact resolution the pipeline uses. Skipping this is the #1
cause of bad vision poses.

### 2. The field map (apriltag-map-app)

Real fields are never exactly the official drawing. The apriltag-map-app measures where
the tags actually are on a given field and exports a field layout JSON.

The same layout is needed in **two places**, and the robot code supplies both:

1. **`PhotonPoseEstimator`** on the robot, for single-tag poses.
2. **PhotonVision** on the Mac, because MultiTag is solved there. It listens on the NetworkTables
   string topic `/photonvision/field_layout` and saves whatever layout it receives. PhotonLib has
   no method for this, so the robot code publishes the file's contents itself. The topic isn't in
   PhotonVision's docs, so recheck it when updating PhotonVision.

The robot code does the PhotonVision half today. Give the same map to `PhotonPoseEstimator` when
pose estimation is added (see [section 4](#4-robot-code-photonlib)).

#### Choosing the field map

The map only changes when the robot code is deployed. Keep one file per field:

```
src/main/deploy/fields/
  test-field-layout.json
```

`FIELD_LAYOUT_FILE` in [Constants.java](src/main/java/first/robot/Constants.java) picks which one
to use:

```java
public static final String FIELD_LAYOUT_FILE = "test-field-layout.json";
```

- **Update a field:** edit its file in `fields/` and redeploy.
- **Switch fields:** put the new file in `fields/`, change `FIELD_LAYOUT_FILE`, and redeploy.

[VisionSubsystem.java](src/main/java/first/robot/subsystems/VisionSubsystem.java) sends the map to
PhotonVision once, when the robot code starts:

```java
// Has to stay open so that PhotonVision still gets the layout if it connects later.
private final StringPublisher fieldLayoutPublisher =
    NetworkTableInstance.getDefault()
        .getStringTopic("/" + PhotonCamera.kTableName + "/field_layout")
        .publish();

// Called once from the constructor.
private void publishFieldLayout() {
  Path file =
      Filesystem.getDeployDirectory()
          .toPath()
          .resolve("fields")
          .resolve(VisionConstants.FIELD_LAYOUT_FILE);
  try {
    // Parse it first so that a broken file is reported here and never sent to PhotonVision.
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
```

- **Check `Vision/activeField` before the first match at a venue.** The wrong field gives poses that
  look fine but are wrong. It shows the `name` inside the JSON, not the file name, so give each
  field its own `name`.
- If the file is missing or broken, the robot console shows "Could not load field map" and
  PhotonVision keeps its previous layout.
- Every start of the robot code replaces PhotonVision's saved layout, so don't upload one by hand.

All the image processing (finding tags, solving their 3D pose) happens on the Mac. When
only **one** tag is visible, PhotonVision sends the tag's position *relative to the
camera* and no field pose. PhotonLib on the robot finishes the job with a little math:
where the tag is on the field (from this copy of the map), the tag's position relative to
the camera, and the camera's position on the robot. If the two copies of the map differ,
MultiTag and single-tag estimates will disagree.

### 3. Camera positions on the robot (turntable calibration)

The robot code needs to know where each camera is relative to the robot center: its
x/y/z position and roll/pitch/yaw. This is the `robotToCamera` transform (axes are
explained in [Coordinate Systems](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/coordinate-systems.html)).

**Calibrate one camera on the turntable, then calculate the other two from it.**

1. **First camera:** use the turntable calibration in
   [TurntableCalibration.java](src/main/java/first/robot/vision/TurntableCalibration.java):
   put a tag in front of the robot, spin the robot in place, and the code fits the circle the
   camera travels on. It finds the camera's distance from the spin axis, height, and tilt.
2. **Other two cameras:** use
   [OtherCamerasCalibration.java](src/main/java/first/robot/vision/OtherCamerasCalibration.java):
   park the robot where every camera sees a tag that is in the field map. They can be different
   tags. The first camera gives the robot's pose on the field, and each other camera's pose on the
   field is compared to it:

   ```java
   // fieldToA and fieldToB: each camera's pose on the field, averaged while the robot is still.
   Pose3d fieldToRobot = fieldToA.transformBy(robotToA.inverse());
   Transform3d robotToB = new Transform3d(fieldToRobot, fieldToB);
   ```

   One tag per camera is enough, but seeing 2+ tags (MultiTag) is more accurate.

**Running step 1 from the dashboard:**

1. Place the robot where the first camera in `CAMERAS` (`frontCam`) can see a tag that is in the
   field map.
2. Turn on `/Tunables/Calibration/Run`. It works while the robot is disabled. The first tag seen is
   used for the whole run (the best one if there are several), and `Calibration/status` shows which.
3. Spin the robot slowly in place, with that tag in view for as much of the turn as possible (45°
   or more). `Calibration/sampleCount` should go up.
4. Turn off `Run`. The result appears in `Calibration/status` as Java code (meters and radians):

   ```java
   new Transform3d(new Translation3d(0.5, 0.0, 0.5), new Rotation3d(0, 0, 0));
   ```

5. The result isn't saved. Paste it into that camera's entry in `CAMERAS` in
   [Constants.java](src/main/java/first/robot/Constants.java):

   ```java
   new CameraConfig("frontCam", new Transform3d(...)),
   ```

Nothing reports how good the result is, so run it two or three times and check that the results
agree with each other and with a tape measure.

**Running step 2 from the dashboard:**

1. Finish step 1 and redeploy with the first camera's result in `CAMERAS`.
2. Park the robot where every camera sees a tag, and don't move it.
3. Turn on `/Tunables/Calibration/RunOthers`. It works while disabled and stops after 3 seconds.
4. Paste `Calibration/rightCam` and `Calibration/leftCam` into their entries in `CAMERAS`.

The calibration relies on two things it can't measure:

- **Height:** spinning only shows how far the camera is above or below the tag. The tag's height
  above the floor comes from its `z` in the field map, so an error there goes straight into the
  camera's `z`.
- **Front of the robot:** the first camera is assumed to have a yaw of 0, so the direction it points
  *is* the robot's front. If it is really turned a little, every camera position is turned by the
  same angle.

This also puts all three cameras in the **same** robot frame (same center, same "forward").
Errors in the tag map or lens calibration carry over, so do those first.

Repeat the calibration whenever a camera mount is bumped or moved.

### 4. Robot code (PhotonLib)

> **PhotonLib has no stable WPILib 2027 release yet.** The code below is written for the dev build
> `v2027.0.0-alpha-2-110-g10c8298f`. What changed from 2026:
>
> - `AprilTagFieldLayout` is now `org.wpilib.fields.Field`, and the field JSON format changed
>   (see [VISION.md](../VISION.md#field-layout)). Source:
>   [allwpilib#9166](https://github.com/wpilibsuite/allwpilib/pull/9166).
> - The field origin is the **center of the field**, with +X toward the blue alliance wall. Poses
>   are not tagged with their coordinate system, so the PhotonVision layout, the robot's layout
>   and the dashboards must all use the same convention. Source:
>   [allwpilib#9590](https://github.com/wpilibsuite/allwpilib/pull/9590).

One `PhotonCamera` + `PhotonPoseEstimator` per physical camera. Every robot loop, for
each camera, read **all** new results (not just the latest), turn each into a pose, and give it
to the drivetrain pose estimator along with how much to trust it. This follows the
pattern in PhotonVision's [PhotonPoseEstimator guide](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html)
(install PhotonLib with the [vendordep instructions](https://docs.photonvision.org/en/latest/docs/programming/photonlib/adding-vendordep.html)).

This is in [VisionSubsystem.java](src/main/java/first/robot/subsystems/VisionSubsystem.java):

```java
private void updateVision() {
  Rotation2d heading = swerve.getState().Pose.getRotation();

  for (var cam : cameras) {
    // PhotonLib keeps the last 1 s of headings, to look up the one matching each frame.
    cam.estimator.addHeadingData(Timer.getMonotonicTimestamp(), heading);

    for (var result : cam.camera.getAllUnreadResults()) {
      // Prefer MultiTag (solved by PhotonVision). Fall back to one tag + robot heading.
      cam.estimator
          .estimateCoprocMultiTagPose(result)
          .or(() -> cam.estimator.estimatePnpDistanceTrigSolvePose(result))
          .ifPresent(
              est -> {
                Telemetry.log("Vision/" + cam.camera.getName(), est.estimatedPose);
                swerve.addVisionMeasurement(
                    est.estimatedPose.toPose2d(),
                    toPhoenixTime(est.timestampSeconds),
                    stdDevsFor(est));
              });
    }
  }
}
```

`toPhoenixTime` is needed because PhotonVision timestamps use WPILib's monotonic clock, and Phoenix's
`addVisionMeasurement` wants the Phoenix clock.

**Sharing results with the calibration:** `getAllUnreadResults()` returns each result only once, and
the calibrations read the cameras the same way. `updateVision` is the subsystem's default command, so
it pauses while a calibration runs and starts again afterwards.

**No swerve robot yet:** [Swerve.java](src/main/java/first/robot/subsystems/Swerve.java) uses made-up
constants. Until it has real ones and real hardware, look at each camera's own pose in
`Vision/<camera name>` instead of `Swerve/pose`.

**Single tag:** `estimatePnpDistanceTrigSolvePose` takes only the distance and direction to the tag
from the camera, and gets the heading from the robot. The angle measured from one tag is the weak
part of a single-tag solve, and the Pigeon is much better at it. This also avoids picking the
wrong one of a single tag's two mirror-image solutions, a risk with the
[PhotonVision docs example](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html)
(`estimateLowestAmbiguityPose`).

Use the swerve pose's rotation, **not the raw Pigeon yaw**. The Pigeon measures changes in heading
accurately, but at power-on it doesn't know which way the robot faces on the field. See
[Auton vs. teleop](#auton-vs-teleop) for how the heading gets set.

PhotonLib method names change between seasons; check the docs for the version you
install. Camera names in `CAMERAS` must match the names set in PhotonVision. Reading
raw results is covered in [Getting Target Data](https://docs.photonvision.org/en/latest/docs/programming/photonlib/getting-target-data.html)
and [Using Target Data](https://docs.photonvision.org/en/latest/docs/programming/photonlib/using-target-data.html).

Wheel odometry needs no code from us: Phoenix 6 updates it in its own high-rate thread.
Vision measurements can arrive slightly late or out of order; the estimator uses the
timestamp to apply them at the right moment in the past. That's why the timestamp
conversion above matters: a wrong clock makes vision fight odometry while driving.

## Trust: standard deviations

The third argument to `addVisionMeasurement` says how wrong this measurement might be
(x meters, y meters, heading radians). Bigger number = trust less.

| Situation                           | Trust          | Example std devs (x, y, θ)  |
|-------------------------------------|----------------|-----------------------------|
| MultiTag, close                     | high           | 0.3 m, 0.3 m, 0.5 rad       |
| Single tag + gyro, close            | medium         | 0.9 m, 0.9 m, never heading |
| Anything far away                   | lower          | scale by distance²          |

One formula covers all of it:

```java
Matrix<N3, N1> stdDevsFor(EstimatedRobotPose est) {
  int tagCount = est.targetsUsed.size();
  double avgDist = est.targetsUsed.stream()
      .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
      .average().orElse(99);

  double xy = (tagCount >= 2 ? 0.3 : 0.9) * (1 + avgDist * avgDist / 30);
  // Single-tag heading IS the robot heading, so it adds nothing. Only MultiTag nudges heading.
  double theta = tagCount >= 2 ? 0.5 * (1 + avgDist * avgDist / 30) : 9999;
  return VecBuilder.fill(xy, xy, theta);
}
```

These numbers are a starting point. Tune them by watching logs (below).

There are no rejection rules (off the field, floating, too far) on purpose. Add one only if a log
shows a bad pose it would have caught.

## Auton vs. teleop

Same code in both. We never call `swerve.resetPose(...)`: the cameras must find the
robot's real spot on the field while it sits there before the match. That needs two
things:

- **The heading must be set before the match.** The pose starts with an arbitrary heading, and
  single-tag positions are wrong until it is corrected. Place the robot where a camera sees 2+
  tags, and MultiTag sets it. Otherwise, set the heading yourself, for example from the auton's
  starting pose (`swerve.resetRotation(...)`).
- **No "close to the current pose" filter.** Phoenix's docs suggest only accepting vision
  within about a meter of the current pose. Don't: the first good reading is always far
  from the starting (0, 0) pose and would be thrown away.

## Debugging with AdvantageScope

`DataLogManager.logNetworkTables(true)` records everything on NetworkTables, which
includes PhotonVision's [raw results](https://docs.photonvision.org/en/latest/docs/additional-resources/nt-api.html)
for every camera (`/photonvision/<camera>/rawBytes`: tags seen, camera-to-tag poses,
MultiTag field-to-camera pose). Add `/photonvision` to the `MultiSubscriber` in
`Robot.java` (next to `/limelight`) so every frame is recorded, not just the latest.

What is **not** on NT unless we publish it is anything the robot code computes. Log,
for **each camera separately**:

- the estimated robot pose (`Pose3d`, after `robotToCamera` and the single-tag solve),
- the std devs it was given.

Then in AdvantageScope's 3D field view, show the final fused pose plus the three per-camera
poses as ghost robots.

- All three ghosts agree and sit on the fused pose → everything is working.
- One camera's ghost is consistently offset or rotated → that camera's `robotToCamera`
  (turntable calibration) is wrong.
- All ghosts jump around near certain tags → that tag's position in the field map is off;
  re-run the apriltag-map-app.
- Ghosts are fine standing still but lag/lead while driving → timestamp / latency issue.

This is the main advantage of keeping cameras independent: you can see which one is
wrong.

## Setup checklist

1. Lens-calibrate each camera in PhotonVision at its pipeline resolution.
2. Map the field with apriltag-map-app; export the layout JSON.
3. Put the layout in `src/main/deploy/fields/`, set `FIELD_LAYOUT_FILE` in `Constants`, and redeploy.
4. Create one AprilTag pipeline per camera: 3D mode, MultiTag on; name the cameras.
5. Point PhotonVision's NetworkTables at the SystemCore.
6. Turntable-calibrate one camera and calculate the other two; enter the three `robotToCamera` transforms in
   `CAMERAS` in `Constants`.
7. Put the Tuner X constants in `Swerve.java`; start with the example std devs.
8. Drive around, check the AdvantageScope ghosts, tune.

## PhotonVision docs

- [MultiTag localization](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html)
  (including uploading the field layout)
- [AprilTag pipelines](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/about-apriltags.html),
  [3D tracking](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/3D-tracking.html),
  [detector types](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/detector-types.html)
- [Coordinate systems](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/coordinate-systems.html)
- [Camera calibration](https://docs.photonvision.org/en/latest/docs/calibration/calibration.html)
- [Networking](https://docs.photonvision.org/en/latest/docs/quick-start/networking.html),
  [camera matching](https://docs.photonvision.org/en/latest/docs/quick-start/camera-matching.html)
- [Time synchronization](https://docs.photonvision.org/en/latest/docs/contributing/design-descriptions/time-sync.html)
- [Installing PhotonLib](https://docs.photonvision.org/en/latest/docs/programming/photonlib/adding-vendordep.html)
- [Getting target data](https://docs.photonvision.org/en/latest/docs/programming/photonlib/getting-target-data.html),
  [using target data](https://docs.photonvision.org/en/latest/docs/programming/photonlib/using-target-data.html)
- [PhotonPoseEstimator](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html)
  (all pose strategies, std dev example)
- [Advanced strategies](https://docs.photonvision.org/en/latest/docs/integration/advancedStrategies.html)
- [NetworkTables API](https://docs.photonvision.org/en/latest/docs/additional-resources/nt-api.html)
- [Simulation (Java)](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html)
  (test the vision code without a robot)
