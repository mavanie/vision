# Vision Subsystem Architecture

Three AprilTag cameras feed PhotonVision on a Mac Mini, which sends results to the robot code
on the SystemCore over NetworkTables.

For pose estimation (robot code, trust, calibration, tuning), see
[vision-pose-estimation.md](systemcore-at-home/vision-pose-estimation.md).

## Overview

```
ThriftyBot camera 1 ─┐
ThriftyBot camera 2 ─┼─ USB-C ─► Mac Mini ─── Ethernet ───► SystemCore
ThriftyBot camera 3 ─┘           PhotonVision     (NT)      robot code + PhotonLib
```

| Part | Role |
|---|---|
| 3x ThriftyBot cameras | Capture images. Each plugs into a USB-C port on the back of the Mac Mini. |
| Mac Mini | Vision coprocessor. Runs PhotonVision, with one AprilTag pipeline per camera. |
| SystemCore | Hosts the NetworkTables server. PhotonLib turns results into robot poses for the swerve pose estimator. |

Each camera is processed independently. The swerve pose estimator does the fusion.

## PhotonVision version

Use the latest dev build until a stable release supports WPILib 2027.

- **Server:** Open the latest `main`
  [CI build](https://github.com/PhotonVision/photonvision/actions/workflows/build.yml?query=branch%3Amain+event%3Apush+is%3Asuccess). Scroll to Artifacts and download the `macarm64.jar` file.
  (under Artifacts).
- **PhotonLib:** In the same Artifacts page, download `photonlib-*.json`
- **Java:** 25.
- Back up the jar and PhotonLib; dev builds disappear.

## Running PhotonVision on the Mac Mini

An Automator app starts PhotonVision and restarts it if it exits. Automator can ask for camera
permission; under launchd, macOS blocks the cameras without asking.

The Mac Mini must log in automatically at power-on, which requires FileVault to be off.

### Files

Everything lives in `/Users/lightning/visionrunner/`:

| File | Purpose |
|---|---|
| `photonvision-macarm64.jar` | Symlink to the current build |
| `PhotonVision.app` | Automator app that runs PhotonVision |
| `photonvision_config/` | Settings and calibrations, created by PhotonVision. Back this up. |
| `photonvision.log` | Console output |

### Java 25

Install with [asdf](https://asdf-vm.com/guide/getting-started.html) (requires [Homebrew](https://brew.sh)):

```bash
brew install asdf
echo 'export PATH="$HOME/.asdf/shims:$PATH"' >> ~/.zshrc && source ~/.zshrc
asdf plugin add java
asdf install java openjdk-25
cd ~/visionrunner && asdf set java openjdk-25
asdf which java   # must match the path in the Automator app
```

### Setup

1. In Automator, create an **Application** with one **Run Shell Script** action:

   ```bash
   cd /Users/lightning/visionrunner || exit 1
   while true; do
     /Users/lightning/.asdf/installs/java/openjdk-25/bin/java -jar photonvision-macarm64.jar --platform=WINDOWS_64 >> photonvision.log 2>&1
     sleep 2
   done
   ```

2. Save it as `~/visionrunner/PhotonVision.app`.
3. Open it from the desktop and allow camera access.
4. Add it in System Settings > General > Login Items & Extensions > Open at Login.

`--platform=WINDOWS_64` bypasses the "platform is unsupported" check on macOS. Do not
use a Linux value: it hides USB cameras.

To restart PhotonVision, reboot the Mac Mini.

### Camera Configuration

In Photon Vision, use the maximum resolution, 1600x1304, at 60 FPS, BGR. In the AprilTag section, set decimate to 2 to get 60 FPS. In the output, enable multi-tag mode.

## Field layout

Upload in PhotonVision under Settings > Import Settings > **Field Layout**. Example:
[field-layout.json](field-layout.json).

```json
{
  "name": "Two-tag test layout",
  "season": "2027",
  "game": "Test",
  "program": "frc",
  "field-dimensions": { "length": 16.541, "width": 8.069 },
  "field-tags": [
    {
      "ID": 1,
      "pose": {
        "translation": { "x": 0.0, "y": 0.0, "z": 1.0 },
        "rotation": { "quaternion": { "W": 1.0, "X": 0.0, "Y": 0.0, "Z": 0.0 } }
      }
    }
  ]
}
```

- Units are meters, measured to the tag's center. With no rotation, a tag faces +X; +Z is up.
- 2026 files are rejected: rename `tags` to `field-tags` and `field` to `field-dimensions`.
- Official 2027 layouts put the origin at field center, +X toward the blue alliance wall. 2026 used a
  corner, so real field data also needs its coordinates converted.

## Vendordeps
- In VSCode, open the wpilib tab and dowload CameraServer and AprilTag.
- Add PhotonLib downloaded above

## Open items

- [ ] Confirm PhotonVision starts and all three cameras reconnect after a reboot.
- [ ] Choose camera names, mounting positions, resolution and frame rate.
- [ ] Assign the Mac Mini a static IP and point PhotonVision at the SystemCore's NetworkTables server.
- [ ] Decide how the Mac Mini is powered on the robot and that it starts up when power is applied.
