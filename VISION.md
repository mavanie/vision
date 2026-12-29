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

This relies on two things being right: the **field layout** (where the tags are) and the **camera
positions** (where each camera is on the robot).

## Updating the field layout

The layouts are in `src/main/deploy/fields/`. The robot code uses the layout itself and also sends it to
PhotonVision, so don't upload one to PhotonVision by hand.

1. Measure the tags with the apriltag-map-app and export the JSON.
2. Put the file in `src/main/deploy/fields/`. Give each field its own `name` inside the JSON.
3. If the file name is new, set `FIELD_LAYOUT_FILE` in `Constants.java` to it.
4. Deploy the robot code.
5. Check that `Vision/fieldLayoutName` shows the right name. If the file is missing or broken, the
   console says "Could not load field layout" and PhotonVision keeps its old layout.

## Setting the camera positions

The robot code needs to know where each camera is on the robot. We set `frontCam` by hand, then use
MultiTag to work out `rightCam` and `leftCam` from it. Redo this whenever a camera is moved or bumped.

**Before you start:** the field layout must be right, and each camera needs a lens calibration in
PhotonVision at the resolution it runs at. Errors in either one carry over.

### Step 1: Set frontCam

1. Get the position of the `frontCam` lens from CAD or a tape measure. Measure from the center of the
   robot, at floor level.
2. Enter it in the `frontCam` entry of `CAMERAS` in `Constants.java`, and deploy.

```java
new Transform3d(new Translation3d(x, y, z), new Rotation3d(roll, pitch, yaw))
```

| Value | Unit | Positive means |
|---|---|---|
| `x`, `y`, `z` | meters | forward, left, up |
| `roll` | radians | left side of the camera tilted up |
| `pitch` | radians | camera pointing down |
| `yaw` | radians | camera turned left |

### Step 2: Calculate rightCam and leftCam

1. Park the robot where every camera sees 2+ tags that are in the field layout. The cameras can look
   at different tags. One tag per camera also works, but it is less accurate.
2. Turn on `/Tunables/Calibration/CalibrateSideCameras`, and don't move the robot. It works while
   disabled and stops after 3 seconds.
3. Copy `Calibration/rightCam/transform` and `Calibration/leftCam/transform` into their entries in
   `CAMERAS`, and deploy.

MultiTag tells us where each camera is on the field. `frontCam` and its position from step 1 give the
robot's pose, and the other two cameras are measured from that. An error in step 1 carries over to
them.

Run step 2 from two or three different spots and check that the results agree.

## Checking that it works

View these in AdvantageScope:

| Value | Shows |
|---|---|
| `Vision/frontCam`, `Vision/rightCam`, `Vision/leftCam` | Where each camera thinks the robot is |
| `Vision/visibleTags` | The tags seen right now |
| `Swerve/pose` | The final robot pose |

- **One camera disagrees with the others:** its position in `CAMERAS` is probably wrong.
- **All cameras jump near one tag:** that tag is probably wrong in the field layout.
