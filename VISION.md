# Vision

Three cameras look for AprilTags so the robot knows where it is on the field.

This page explains how it works. For setup steps, code details and tuning, see
[vision-pose-estimation.md](vision-pose-estimation.md).

## Overview

```
frontCam ─┐
rightCam ─┼─ USB-C ─► Mac Mini ──── Ethernet ────► SystemCore
leftCam  ─┘           PhotonVision  (NetworkTables)  robot code + PhotonLib
```

| Part | Role |
|---|---|
| 3x ThriftyBot cameras | Capture images. |
| Mac Mini | Runs PhotonVision, which finds the tags and works out where they are relative to each camera. |
| SystemCore | Turns those results into robot poses and gives them to the swerve pose estimator. |

## How it works

Wheel odometry and the gyro track the robot, but they drift. Tags have known positions on the
field, so seeing one lets us correct the drift.

1. PhotonVision finds the tags in each image and records when it was taken.
2. For each camera, the robot code works out where the robot is:
   - **2+ tags (MultiTag):** PhotonVision uses all the tags together. This is the most accurate, and
     it also gives the robot's heading.
   - **1 tag:** the robot code uses the distance and direction to the tag, plus the heading from
     the swerve pose. If that heading is wrong, the position is wrong too.
3. Each pose goes to the swerve pose estimator with how much to trust it. More tags and shorter
   distances are trusted more.

The cameras are never combined with each other. Each one gives its own answer, and the swerve pose
estimator blends them with the odometry.

This relies on two things being right: the **field layout** (where the tags are) and the **camera
positions** (where each camera is on the robot).

### Code

| File | Purpose |
|---|---|
| [Vision.java](src/main/java/first/robot/subsystems/Vision.java) | Reads the cameras, updates the swerve pose, sends the field layout to PhotonVision |
| [Constants.java](src/main/java/first/robot/Constants.java) | `CAMERAS` (names and positions) and `FIELD_LAYOUT_FILE` |
| [FrontCameraCalibration.java](src/main/java/first/robot/vision/FrontCameraCalibration.java) | Finds where `frontCam` is |
| [SideCameraCalibration.java](src/main/java/first/robot/vision/SideCameraCalibration.java) | Finds where `rightCam` and `leftCam` are |
| [Swerve.java](src/main/java/first/robot/subsystems/Swerve.java) | Holds the robot's pose. Its constants are made up until we have a swerve robot. |

## Updating the field layout

The layouts are in `src/main/deploy/fields/`. The robot code uses the layout itself and also sends it to
PhotonVision, so don't upload one to PhotonVision by hand.

1. Measure the tags with the apriltag-map-app and export the JSON.
2. Put the file in `src/main/deploy/fields/`. Give each field its own `name` inside the JSON.
3. If the file name is new, set `FIELD_LAYOUT_FILE` in `Constants.java` to it.
4. Deploy the robot code.
5. Check that `Vision/fieldLayoutName` shows the right name. If the file is missing or broken, the
   console says "Could not load field layout" and PhotonVision keeps its old layout.

## Calibrating the cameras

This finds where each camera is on the robot. Redo it whenever a camera is moved or bumped.

**Before you start:** the field layout must be right, and each camera needs a lens calibration in
PhotonVision at the resolution it runs at. Errors in either one carry over. Both steps below work
while the robot is disabled.

### Step 1: frontCam

1. Put the robot where `frontCam` sees a tag that is in the field layout.
2. Turn on `/Tunables/Calibration/CalibrateFrontCamera`.
3. Slowly spin the robot in place, at least 45°, keeping the tag in view.
   `Calibration/frontCam/sampleCount` should go up.
4. Turn off `CalibrateFrontCamera`.
5. Copy `Calibration/frontCam/transform` into the `frontCam` entry of `CAMERAS`, and deploy.

The camera swings around the robot's center as it spins, and the code fits that circle. Two things
can't be measured this way:

- **Height** comes from the tag's height (`z`) in the field layout.
- **Yaw** is assumed to be 0, so the way `frontCam` points is the front of the robot.

### Step 2: rightCam and leftCam

1. Park the robot where every camera sees a tag that is in the field layout. They can be different
   tags, and 2+ tags per camera is better.
2. Turn on `/Tunables/Calibration/CalibrateSideCameras`, and don't move the robot. It stops after 3 seconds.
3. Copy `Calibration/rightCam/transform` and `Calibration/leftCam/transform` into their entries in
   `CAMERAS`, and deploy.

`frontCam` gives the robot's pose, and the other two cameras are measured from that. An error in
step 1 carries over to them.

Run each step two or three times and check that the results agree.

## Checking that it works

View these in AdvantageScope:

| Value | Shows |
|---|---|
| `Vision/frontCam`, `Vision/rightCam`, `Vision/leftCam` | Where each camera thinks the robot is |
| `Vision/visibleTags` | The tags seen right now |
| `Swerve/pose` | The final robot pose |

- **One camera disagrees with the others:** its position in `CAMERAS` is probably wrong.
- **All cameras jump near one tag:** that tag is probably wrong in the field layout.
