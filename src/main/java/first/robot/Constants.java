// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.List;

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
    /** These must match the camera names set in PhotonVision exactly, including case. */
    public static final List<String> CAMERA_NAMES = List.of("frontCam", "rightCam", "leftCam");

    /** Field map to use, from src/main/deploy/fields. Redeploy after changing this or the file. */
    public static final String FIELD_LAYOUT_FILE = "test-field-layout.json";
  }
}
