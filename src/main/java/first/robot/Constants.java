// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.List;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.geometry.Rotation3d;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
  }

  public static class VisionConstants {
    public record CameraConfig(String name, Transform3d robotToCamera) {}

    /** The front camera must be first, because the calibrations use the first one as the front. */
    public static final List<CameraConfig> CAMERAS = List.of(
      new CameraConfig("frontCam", new Transform3d(new Translation3d(0.1649, 0.0114, 0.7684), new Rotation3d(0.01746, 0.01244, -0.00000))),
      new CameraConfig("rightCam", new Transform3d(new Translation3d(0.1789, -0.0484, 0.7962), new Rotation3d(0.00272, 0.04219, -0.93564))),
      new CameraConfig("leftCam", new Transform3d(new Translation3d(0.1521, 0.0900, 0.7467), new Rotation3d(0.03516, -0.01244, 0.77180)))
    );

    /** Field layout to use, from src/main/deploy/fields. Redeploy after changing this or the file. */
    public static final String FIELD_LAYOUT_FILE = "test-field-layout.json";
  }
}
