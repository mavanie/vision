package first.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants.PigeonArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import org.wpilib.command2.Subsystem;
import org.wpilib.telemetry.Telemetry;

/**
 * Minimal swerve drivetrain that only tracks the robot's pose. It has no commands to drive.
 *
 * <p>getState() and addVisionMeasurement() come from Phoenix's SwerveDrivetrain, which updates the
 * wheel odometry in its own thread.
 */
public class Swerve extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2>
    implements Subsystem {
  // Made-up values, because there is no swerve robot. Replace them with the ones from Tuner X.
  private static final SwerveDrivetrainConstants<Pigeon2Configuration> DRIVETRAIN =
      new SwerveDrivetrainConstants<Pigeon2Configuration>()
          .withPigeonType(PigeonArrangement.Pigeon2)
          .withPigeonId(62);

  private static final SwerveModuleConstants<?, ?, ?>[] MODULES = {
    module(50, 0.25, 0.25), // front left
    module(53, 0.25, -0.25), // front right
    module(56, -0.25, 0.25), // back left
    module(59, -0.25, -0.25) // back right
  };

  /** Uses three CAN IDs in a row, starting at firstId. */
  private static SwerveModuleConstants<?, ?, ?> module(int firstId, double x, double y) {
    var module =
        new SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>();
    module.DriveMotorId = firstId;
    module.SteerMotorId = firstId + 1;
    module.EncoderId = firstId + 2;
    module.LocationX = x;
    module.LocationY = y;
    module.DriveMotorGearRatio = 6;
    module.SteerMotorGearRatio = 12;
    module.WheelRadius = 0.05;
    return module;
  }

  /** This creates the motors, encoders and Pigeon. */
  public Swerve() {
    super(TalonFX::new, TalonFX::new, CANcoder::new, Pigeon2::new, DRIVETRAIN, MODULES);
    register(); // Needed for periodic() to run, because this doesn't extend SubsystemBase.
  }

  @Override
  public void periodic() {
    Telemetry.log("Swerve/pose", getState().Pose);
  }
}
